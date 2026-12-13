/**
 * @file
 * @brief   High-level SD card initialization, block read/write, and self-test implementation.
 */

#include "sd_card.h"
#include <string.h>

/**
 * @name    SD Command Indices
 * @{
 */
#define SD_CMD0_GO_IDLE_STATE 0U
#define SD_CMD2_ALL_SEND_CID 2U
#define SD_CMD3_SEND_REL_ADDR 3U
#define SD_CMD5_IO_SEND_OP_COND 5U
#define SD_CMD7_SEL_DESEL_CARD 7U
#define SD_CMD8_SEND_IF_COND 8U
#define SD_CMD9_SEND_CSD 9U
#define SD_CMD13_SEND_STATUS 13U
#define SD_CMD16_SET_BLOCKLEN 16U
#define SD_CMD55_APP_CMD 55U
#define SD_ACMD6_SET_BUS_WIDTH 6U
#define SD_ACMD41_SD_SEND_OP_COND 41U

#define SD_CMD12_STOP_TRANSMISSION   12U
#define SD_CMD17_READ_SINGLE_BLOCK   17U
#define SD_CMD18_READ_MULTIPLE_BLOCK 18U
#define SD_CMD24_WRITE_BLOCK         24U
#define SD_CMD25_WRITE_MULTIPLE_BLK  25U
/** @} */

/**
 * @name    R1 Response Bits (Card Errors and State)
 * @{
 */
#define SD_R1_ERROR_MASK 0xFDF98008UL
#define SD_R1_CURRENT_STATE_Msk (0x0FUL << 9)
#define SD_R1_STATE_TRAN (4UL << 9)

#define SD_R1_ILLEGAL_CMD_BIT (1UL << 22)
#define SD_R1_APP_CMD_BIT (1UL << 5)
/** @} */

/**
 * @brief   Sends an application-specific SD command (CMD55 followed by ACMD).
 * @param   rca       Relative Card Address (0 in Idle state).
 * @param   acmd_idx  Application command index.
 * @param   arg       Command argument.
 * @param   resp_type Expected response type for the ACMD.
 * @param   resp_buf  Pointer to buffer for storing the ACMD response.
 * @return  SD_OK on success, or an error status from @ref sd_status_t.
 */
static sd_status_t sd_send_app_cmd(uint16_t rca, uint8_t acmd_idx, uint32_t arg,
                                   sdmmc_resp_type_t resp_type,
                                   uint32_t *resp_buf) {
  uint32_t r1 = 0U;
  sdmmc_ll_status_t st;

  st = sdmmc_ll_send_cmd(SD_CMD55_APP_CMD, ((uint32_t)rca << 16),
                         SDMMC_RESP_SHORT_CRC, false, false, &r1,
                         SDMMC_LL_CMD_TIMEOUT_MS);
  if (st != SDMMC_LL_OK) {
    return (st == SDMMC_LL_ERR_TIMEOUT) ? SD_ERR_NO_CARD : SD_ERR_CMD_FAIL;
  }

  uint32_t err = r1 & SD_R1_ERROR_MASK;
  /* In Idle state (rca == 0), ignore residual ILLEGAL_COMMAND from probing CMD8
     (for SD v1.x) if CMD55 itself was accepted by the card (APP_CMD == 1) */
  if ((rca == 0U) && ((r1 & SD_R1_APP_CMD_BIT) != 0U)) {
    err &= ~SD_R1_ILLEGAL_CMD_BIT;
  }
  if (err != 0U) {
    return SD_ERR_CARD_STATUS;
  }

  st = sdmmc_ll_send_cmd(acmd_idx, arg, resp_type, false, false, resp_buf,
                         SDMMC_LL_CMD_TIMEOUT_MS);
  if (st != SDMMC_LL_OK) {
    return (st == SDMMC_LL_ERR_TIMEOUT) ? SD_ERR_NO_CARD : SD_ERR_CMD_FAIL;
  }

  return SD_OK;
}

/**
 * @brief   Parses raw 128-bit CID register words into an @ref sd_cid_t structure.
 * @param   r   Array of 4 response words containing the raw CID.
 * @param   cid Pointer to destination @ref sd_cid_t structure.
 */
static void sd_parse_cid(const uint32_t r[4], sd_cid_t *cid) {
  cid->mid = (uint8_t)((r[0] >> 24) & 0xFFU);
  cid->oid[0] = (char)((r[0] >> 16) & 0xFFU);
  cid->oid[1] = (char)((r[0] >> 8) & 0xFFU);
  cid->oid[2] = '\0';

  cid->pnm[0] = (char)(r[0] & 0xFFU);
  cid->pnm[1] = (char)((r[1] >> 24) & 0xFFU);
  cid->pnm[2] = (char)((r[1] >> 16) & 0xFFU);
  cid->pnm[3] = (char)((r[1] >> 8) & 0xFFU);
  cid->pnm[4] = (char)(r[1] & 0xFFU);
  cid->pnm[5] = '\0';

  cid->prv = (uint8_t)((r[2] >> 24) & 0xFFU);
  cid->psn = ((r[2] & 0x00FFFFFFUL) << 8) | ((r[3] >> 24) & 0xFFU);

  uint16_t mdt = (uint16_t)((r[3] >> 8) & 0x0FFFU);
  cid->mdt_year = (uint16_t)(2000U + ((mdt >> 4) & 0xFFU));
  cid->mdt_month = (uint8_t)(mdt & 0x0FU);
}

/**
 * @brief   Parses raw 128-bit CSD register words into an @ref sd_csd_t structure.
 * @param   r   Array of 4 response words containing the raw CSD.
 * @param   csd Pointer to destination @ref sd_csd_t structure.
 */
static void sd_parse_csd(const uint32_t r[4], sd_csd_t *csd) {
  csd->csd_ver = (uint8_t)((r[0] >> 30) & 0x03U);
  csd->tran_speed = (uint8_t)(r[0] & 0xFFU);
  csd->block_size = 512U;

  if (csd->csd_ver == 0U) {
    /* CSD Version 1.0 (SDSC, including 256 MB cards) */
    uint32_t read_bl_len = (r[1] >> 16) & 0x0FU;
    uint32_t c_size = ((r[1] & 0x03FFUL) << 2) | ((r[2] >> 30) & 0x03UL);
    uint32_t c_size_mult = (r[2] >> 15) & 0x07UL;

    uint64_t block_len = 1ULL << read_bl_len;
    uint64_t mult = 1ULL << (c_size_mult + 2U);
    csd->capacity_bytes = (uint64_t)(c_size + 1U) * mult * block_len;
    csd->sector_count = (uint32_t)(csd->capacity_bytes / 512ULL);
  } else if (csd->csd_ver == 1U) {
    /* CSD Version 2.0 (SDHC / SDXC) */
    uint32_t c_size = ((r[1] & 0x3FUL) << 16) | ((r[2] >> 16) & 0xFFFFUL);
    csd->capacity_bytes = (uint64_t)(c_size + 1U) * 512ULL * 1024ULL;
    csd->sector_count = (c_size + 1U) * 1024U;
  } else {
    csd->capacity_bytes = 0ULL;
    csd->sector_count = 0U;
  }
}

/**
 * @brief   Initializes the SD card, reads card registers, and configures 4-bit 25 MHz mode.
 * @param   info Pointer to @ref sd_card_info_t structure to populate.
 * @return  SD_OK on success, or an error status from @ref sd_status_t.
 */
sd_status_t sd_card_init(__IO sd_card_info_t *info) {
  if (info == NULL) {
    return SD_ERR_CMD_FAIL;
  }
  memset(info, 0, sizeof(*info));

  uint32_t resp[4] = {0};
  sdmmc_ll_status_t ll_st;
  sd_status_t st;

  /* 1. Initialize SDMMC1 hardware (<= 400 kHz, 1-bit, 74+ clocks) */
  sdmmc_ll_init();

  /* 2. CMD0: Reset card to Idle state */
  ll_st = sdmmc_ll_send_cmd(SD_CMD0_GO_IDLE_STATE, 0U, SDMMC_RESP_NONE, false,
                            false, NULL, SDMMC_LL_CMD_TIMEOUT_MS);
  if (ll_st != SDMMC_LL_OK) {
    return SD_ERR_CMD_FAIL;
  }
  SDMMC_LL_DELAY_MS(1U);

  /* 3. CMD8: Check 2.7-3.6V voltage support (check pattern 0x1AA) */
  bool is_sd_v2 = false;

  ll_st = sdmmc_ll_send_cmd(SD_CMD8_SEND_IF_COND, 0x000001AAUL,
                            SDMMC_RESP_SHORT_CRC, false, false, resp,
                            SDMMC_LL_CMD_TIMEOUT_MS);

  if (ll_st == SDMMC_LL_OK) {
    if ((resp[0] & (1UL << 22)) != 0U) {
      /* ILLEGAL_COMMAND: SD v1.x, CMD8 is not supported */
      is_sd_v2 = false;
    } else if ((resp[0] & 0xFFFUL) == 0x1AAUL) {
      is_sd_v2 = true;
    } else {
      return SD_ERR_UNSUPPORTED;
    }
  } else if (ll_st != SDMMC_LL_ERR_TIMEOUT) {
    return SD_ERR_CMD_FAIL;
  }
  /* TIMEOUT or ILLEGAL_COMMAND: legacy SD v1.x */

  /* 4-5. CMD55 + ACMD41: Initialize SD Memory */
  uint32_t acmd41_arg = 0x00FF8000UL; /* 2.7 - 3.6 V voltage window */

  if (is_sd_v2) {
    acmd41_arg |= (1UL << 30); /* HCS = 1 */
  }

  uint32_t start = SDMMC_LL_GET_TICK_MS();

  while (1) {
    st = sd_send_app_cmd(0U, SD_ACMD41_SD_SEND_OP_COND, acmd41_arg,
                         SDMMC_RESP_SHORT_NOCRC, resp);

    if (st != SD_OK) {
      /* On CMD55 timeout, check if the card is SDIO (CMD5) */
      if (st == SD_ERR_NO_CARD) {
        if (sdmmc_ll_send_cmd(SD_CMD5_IO_SEND_OP_COND, 0U,
                              SDMMC_RESP_SHORT_NOCRC, false, false, resp,
                              SDMMC_LL_CMD_TIMEOUT_MS) == SDMMC_LL_OK) {
          if (((resp[0] >> 28) & 0x07U) > 0U) {
            info->type = SD_TYPE_SDIO_UNSUPP;
            return SD_ERR_UNSUPPORTED;
          }
        }
      }
      return st;
    }

    if ((resp[0] & (1UL << 31)) != 0U) {
      /* Busy = 1: card initialization complete */
      info->ocr = resp[0];
      break;
    }

    if ((SDMMC_LL_GET_TICK_MS() - start) > 1200U) {
      return SD_ERR_TIMEOUT;
    }

    SDMMC_LL_DELAY_MS(10U);
  }

  /* 6. Determine card type from CCS (OCR bit 30) */
  if ((info->ocr & (1UL << 30)) != 0U) {
    info->type = SD_TYPE_SDHC_SDXC;
  } else {
    info->type = is_sd_v2 ? SD_TYPE_SDSC_V2 : SD_TYPE_SDSC_V1;
  }

  /* 7. CMD2: Read CID (136 bits) */
  ll_st = sdmmc_ll_send_cmd(SD_CMD2_ALL_SEND_CID, 0U, SDMMC_RESP_LONG, false,
                            false, info->raw_cid, SDMMC_LL_CMD_TIMEOUT_MS);
  if (ll_st != SDMMC_LL_OK) {
    return SD_ERR_CMD_FAIL;
  }
  sd_parse_cid(info->raw_cid, &info->cid);

  /* 8. CMD3: Obtain Relative Card Address (RCA) */
  ll_st = sdmmc_ll_send_cmd(SD_CMD3_SEND_REL_ADDR, 0U, SDMMC_RESP_SHORT_CRC,
                            false, false, resp, SDMMC_LL_CMD_TIMEOUT_MS);
  if (ll_st != SDMMC_LL_OK) {
    return SD_ERR_CMD_FAIL;
  }
  info->rca = (uint16_t)((resp[0] >> 16) & 0xFFFFU);

  /* 9. CMD9: Read CSD — executed in Stand-by state before CMD7 */
  ll_st = sdmmc_ll_send_cmd(SD_CMD9_SEND_CSD, ((uint32_t)info->rca << 16),
                            SDMMC_RESP_LONG, false, false, info->raw_csd,
                            SDMMC_LL_CMD_TIMEOUT_MS);
  if (ll_st != SDMMC_LL_OK) {
    return SD_ERR_CMD_FAIL;
  }
  sd_parse_csd(info->raw_csd, &info->csd);

  /* 10. CMD7: Select card (transition to Transfer State, R1b response) */
  ll_st = sdmmc_ll_send_cmd(SD_CMD7_SEL_DESEL_CARD, ((uint32_t)info->rca << 16),
                            SDMMC_RESP_R1B, false, false, resp,
                            SDMMC_LL_BUSY_TIMEOUT_MS);
  if (ll_st != SDMMC_LL_OK) {
    return SD_ERR_CMD_FAIL;
  }
  if ((resp[0] & SD_R1_ERROR_MASK) != 0U) {
    return SD_ERR_CARD_STATUS;
  }

  /* 11. CMD16: Set 512-byte block length for SDSC */
  if (info->type != SD_TYPE_SDHC_SDXC) {
    ll_st = sdmmc_ll_send_cmd(SD_CMD16_SET_BLOCKLEN, 512U, SDMMC_RESP_SHORT_CRC,
                              false, false, resp, SDMMC_LL_CMD_TIMEOUT_MS);
    if (ll_st != SDMMC_LL_OK) {
      return SD_ERR_CMD_FAIL;
    }
    if ((resp[0] & SD_R1_ERROR_MASK) != 0U) {
      return SD_ERR_CARD_STATUS;
    }
  }

  /* 12. Switch bus to 4-bit width: CMD55 + ACMD6(2) */
  info->bus_width = 1U;

  st = sd_send_app_cmd(info->rca, SD_ACMD6_SET_BUS_WIDTH, 2U,
                       SDMMC_RESP_SHORT_CRC, resp);

  if ((st == SD_OK) && ((resp[0] & SD_R1_ERROR_MASK) == 0U)) {
    if (sdmmc_ll_set_bus_width(4U) == SDMMC_LL_OK) {
      info->bus_width = 4U;
    }
  }

  /* 13. Raise bus clock frequency to 25 MHz (DS) */
  info->bus_clock_hz = sdmmc_ll_set_bus_clock(SDMMC_LL_DS_CLK_HZ);

  /* 14. Verification poll via CMD13 at 25 MHz */
  ll_st = sdmmc_ll_send_cmd(SD_CMD13_SEND_STATUS, ((uint32_t)info->rca << 16),
                            SDMMC_RESP_SHORT_CRC, false, false, resp,
                            SDMMC_LL_CMD_TIMEOUT_MS);
  if (ll_st != SDMMC_LL_OK) {
    return SD_ERR_CMD_FAIL;
  }

  info->last_r1_status = resp[0];

  if (((resp[0] & SD_R1_ERROR_MASK) != 0U) ||
      ((resp[0] & SD_R1_CURRENT_STATE_Msk) != SD_R1_STATE_TRAN)) {
    return SD_ERR_CARD_STATUS;
  }

  info->initialized = true;
  return SD_OK;
}

/**
 * @brief   Polls the card via CMD13 until it enters Transfer state and is ready for data.
 * @param   info       Pointer to initialized @ref sd_card_info_t structure.
 * @param   timeout_ms Maximum wait time in milliseconds.
 * @return  SD_OK when ready, or an error status from @ref sd_status_t.
 */
static sd_status_t sd_wait_card_ready(const sd_card_info_t *info, uint32_t timeout_ms)
{
    uint32_t resp = 0U;
    uint32_t start = SDMMC_LL_GET_TICK_MS();

    while (1) {
        sdmmc_ll_status_t st = sdmmc_ll_send_cmd(SD_CMD13_SEND_STATUS,
                                                 ((uint32_t)info->rca << 16),
                                                 SDMMC_RESP_SHORT_CRC,
                                                 false, false, &resp,
                                                 SDMMC_LL_CMD_TIMEOUT_MS);
        if (st == SDMMC_LL_OK) {
            if ((resp & SD_R1_ERROR_MASK) != 0U) {
                return SD_ERR_CARD_STATUS;
            }
            /* Card is in TRAN (4) state and READY_FOR_DATA (bit 8) == 1 */
            if (((resp & SD_R1_CURRENT_STATE_Msk) == SD_R1_STATE_TRAN) &&
                ((resp & (1UL << 8)) != 0U)) {
                return SD_OK;
            }
        }
        if ((SDMMC_LL_GET_TICK_MS() - start) > timeout_ms) {
            return SD_ERR_TIMEOUT;
        }
        SDMMC_LL_DELAY_MS(1U);
    }
}

/**
 * @brief   Converts a logical sector index to an SD command address argument.
 * @param   info   Pointer to initialized @ref sd_card_info_t structure.
 * @param   sector Logical 512-byte sector index.
 * @return  Block address for SDHC/SDXC, or byte offset for SDSC.
 */
static uint32_t sd_sector_to_arg(const sd_card_info_t *info, uint32_t sector)
{
    return (info->type == SD_TYPE_SDHC_SDXC) ? sector : (sector * 512UL);
}

/**
 * @brief   Executes a single or multi-block DMA read/write chunk transfer.
 * @param   info    Pointer to initialized @ref sd_card_info_t structure.
 * @param   sector  Starting logical 512-byte sector.
 * @param   count   Number of sectors in this chunk.
 * @param   dma_buf Pointer to DMA-accessible buffer.
 * @param   is_read true for read transfer, false for write transfer.
 * @return  SD_OK on success, or an error status from @ref sd_status_t.
 */
static sd_status_t sd_transfer_chunk(const sd_card_info_t *info,
                                     uint32_t sector,
                                     uint32_t count,
                                     void *dma_buf,
                                     bool is_read)
{
    bool open_ended = (count > 1U);
    uint8_t cmd_idx = is_read
                      ? (open_ended ? SD_CMD18_READ_MULTIPLE_BLOCK : SD_CMD17_READ_SINGLE_BLOCK)
                      : (open_ended ? SD_CMD25_WRITE_MULTIPLE_BLK : SD_CMD24_WRITE_BLOCK);

    sdmmc_ll_status_t st = sdmmc_ll_setup_transfer(dma_buf, count, 512U, is_read, open_ended,
                                                   is_read ? 300U : 600U);
    if (st != SDMMC_LL_OK) {
        return SD_ERR_DATA_FAIL;
    }

    uint32_t resp = 0U;
    uint32_t arg  = sd_sector_to_arg(info, sector);
    st = sdmmc_ll_send_cmd(cmd_idx, arg, SDMMC_RESP_SHORT_CRC,
                           true, false, &resp, SDMMC_LL_CMD_TIMEOUT_MS);
    if ((st != SDMMC_LL_OK) || ((resp & SD_R1_ERROR_MASK) != 0U)) {
        (void)sdmmc_ll_abort_transfer(); /* Must return DPSM to Idle state (Table 463!) */
        return SD_ERR_CMD_FAIL;
    }

    uint32_t evt_flags = 0U;
    st = sdmmc_ll_wait_transfer(is_read ? 500U : 1000U, &evt_flags);
    if (st != SDMMC_LL_OK) {
        (void)sdmmc_ll_abort_transfer();
        return SD_ERR_DATA_FAIL;
    }

    /* For multi-block transfer (CMD18/CMD25), CMD12 must be sent */
    if (open_ended) {
        st = sdmmc_ll_send_cmd(SD_CMD12_STOP_TRANSMISSION, 0U, SDMMC_RESP_R1B,
                               false, is_read, &resp, SDMMC_LL_BUSY_TIMEOUT_MS);
        if (st != SDMMC_LL_OK) {
            return SD_ERR_CMD_FAIL;
        }
    }

    if (!is_read) {
        return sd_wait_card_ready(info, 500U);
    }
    return SD_OK;
}

/**
 * @brief   Reads one or more 512-byte sectors from the SD card.
 * @param   info   Pointer to initialized @ref sd_card_info_t structure.
 * @param   sector Starting logical 512-byte sector.
 * @param   count  Number of sectors to read.
 * @param   buf    Destination buffer.
 * @return  SD_OK on success, or an error status from @ref sd_status_t.
 */
sd_status_t sd_card_read_blocks(const sd_card_info_t *info,
                                uint32_t sector,
                                uint32_t count,
                                uint8_t *buf)
{
    if ((info == NULL) || !info->initialized || (buf == NULL) || (count == 0U)) {
        return SD_ERR_PARAM;
    }
    if ((sector + count) > info->csd.sector_count) {
        return SD_ERR_PARAM;
    }

    uint32_t max_chunk_sectors = SDMMC_LL_NC_DMA_BUF_SIZE / 512U;
    bool zero_copy = sdmmc_ll_is_nc_dma_addr(buf);
    uint8_t *nc_buf = sdmmc_ll_get_dma_nc_buf();

    while (count > 0U) {
        uint32_t chunk = zero_copy ? count : ((count > max_chunk_sectors) ? max_chunk_sectors : count);
        void *target   = zero_copy ? (void *)buf : (void *)nc_buf;

        sd_status_t st = sd_transfer_chunk(info, sector, chunk, target, true);
        if (st != SD_OK) {
            return st;
        }

        if (!zero_copy) {
            memcpy(buf, nc_buf, chunk * 512U);
        }

        sector += chunk;
        buf    += chunk * 512U;
        count  -= chunk;
    }
    return SD_OK;
}

/**
 * @brief   Writes one or more 512-byte sectors to the SD card.
 * @param   info   Pointer to initialized @ref sd_card_info_t structure.
 * @param   sector Starting logical 512-byte sector.
 * @param   count  Number of sectors to write.
 * @param   buf    Source buffer.
 * @return  SD_OK on success, or an error status from @ref sd_status_t.
 */
sd_status_t sd_card_write_blocks(const sd_card_info_t *info,
                                 uint32_t sector,
                                 uint32_t count,
                                 const uint8_t *buf)
{
    if ((info == NULL) || !info->initialized || (buf == NULL) || (count == 0U)) {
        return SD_ERR_PARAM;
    }
    if ((sector + count) > info->csd.sector_count) {
        return SD_ERR_PARAM;
    }

    uint32_t max_chunk_sectors = SDMMC_LL_NC_DMA_BUF_SIZE / 512U;
    bool zero_copy = sdmmc_ll_is_nc_dma_addr(buf);
    uint8_t *nc_buf = sdmmc_ll_get_dma_nc_buf();

    while (count > 0U) {
        uint32_t chunk = zero_copy ? count : ((count > max_chunk_sectors) ? max_chunk_sectors : count);
        void *source   = zero_copy ? (void *)buf : (void *)nc_buf;

        if (!zero_copy) {
            memcpy(nc_buf, buf, chunk * 512U);
        }

        sd_status_t st = sd_transfer_chunk(info, sector, chunk, source, false);
        if (st != SD_OK) {
            return st;
        }

        sector += chunk;
        buf    += chunk * 512U;
        count  -= chunk;
    }
    return SD_OK;
}

/**
 * @brief   Performs a read (and optional non-destructive write/verify) self-test on the SD card.
 * @param   info        Pointer to initialized @ref sd_card_info_t structure.
 * @param   test_write  If true, performs a write/read/restore test on the last sector.
 * @param   out_mbr_sig Optional pointer to store the 16-bit MBR signature from sector 0.
 * @return  SD_OK on success, or an error status from @ref sd_status_t.
 */
sd_status_t sd_card_self_test(const sd_card_info_t *info,
                              bool test_write,
                              uint16_t *out_mbr_sig)
{
    static uint8_t sec0[512];
    static uint8_t orig_buf[512];
    static uint8_t wr_buf[512];
    static uint8_t rd_buf[512];

    /* 1. Read sector 0 (MBR / Boot Sector) */
    sd_status_t st = sd_card_read_blocks(info, 0U, 1U, sec0);
    if (st != SD_OK) {
        return st;
    }
    if (out_mbr_sig != NULL) {
        *out_mbr_sig = (uint16_t)sec0[510] | ((uint16_t)sec0[511] << 8);
    }

    if (!test_write) {
        return SD_OK;
    }

    /* 2. Write/read test on the last sector with backup and restore */
    uint32_t test_sec = info->csd.sector_count - 1U;
    st = sd_card_read_blocks(info, test_sec, 1U, orig_buf);
    if (st != SD_OK) {
        return st;
    }

    for (uint32_t i = 0U; i < 512U; i++) {
        wr_buf[i] = (uint8_t)((i ^ 0xA5U) & 0xFFU);
    }

    st = sd_card_write_blocks(info, test_sec, 1U, wr_buf);
    if (st != SD_OK) {
        return st;
    }

    memset(rd_buf, 0, sizeof(rd_buf));
    st = sd_card_read_blocks(info, test_sec, 1U, rd_buf);
    if (st != SD_OK) {
        return st;
    }

    int diff = memcmp(wr_buf, rd_buf, 512U);

    /* Restore original sector */
    sd_status_t st_rest = sd_card_write_blocks(info, test_sec, 1U, orig_buf);
    if (diff != 0) {
        return SD_ERR_DATA_FAIL;
    }
    return st_rest;
}