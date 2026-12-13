/**
 * @file
 * @brief   CMSIS-Driver MCI implementation for STM32H7 SDMMC1.
 */

#include "Driver_MCI.h"
#include "sdmmc_ll.h"
#include <string.h>

/** @brief Driver version (major.minor). */
#define ARM_MCI_DRV_VERSION ARM_DRIVER_VERSION_MAJOR_MINOR(1, 0)

/* ============================================================================
 * CARD DETECT (CD) SENSOR CONFIGURATION (PD4 <- SB2 <- MicroSD_SW)
 * ==========================================================================*/
#define MCI_USE_CD_PIN           0U  /**< 1 = read PD4; 0 = always assume card is inserted. */
#define MCI_CD_ACTIVE_LOW        1U  /**< 1 = PD4==0 means "card inserted". */
#define MCI_CD_PORT              GPIOD          /**< GPIO port for Card Detect pin. */
#define MCI_CD_PIN               LL_GPIO_PIN_4  /**< GPIO pin for Card Detect. */

/** @brief Bitmask of all command interrupts used by Driver_MCI. */
#define MCI_CMD_IRQ_MASK   (SDMMC_MASK_CMDRENDIE  | SDMMC_MASK_CMDSENTIE | \
                            SDMMC_MASK_CCRCFAILIE | SDMMC_MASK_CTIMEOUTIE)

/** @brief Bitmask of R1b busy-wait interrupts used by Driver_MCI. */
#define MCI_BUSY_IRQ_MASK  (SDMMC_MASK_BUSYD0ENDIE | SDMMC_MASK_DTIMEOUTIE)

/** @brief Bitmask of all data transfer interrupts used by Driver_MCI. */
#define MCI_DATA_IRQ_MASK  (SDMMC_MASK_DATAENDIE  | SDMMC_MASK_DCRCFAILIE | \
                            SDMMC_MASK_DTIMEOUTIE | SDMMC_MASK_TXUNDERRIE | \
                            SDMMC_MASK_RXOVERRIE  | SDMMC_MASK_DABORTIE)

/** @brief CMSIS-Driver MCI version information. */
static const ARM_DRIVER_VERSION s_driver_version = {
    ARM_MCI_API_VERSION,
    ARM_MCI_DRV_VERSION
};

/** @brief CMSIS-Driver MCI capabilities structure. */
static const ARM_MCI_CAPABILITIES s_driver_capabilities = {
    .cd_state          = MCI_USE_CD_PIN, /**< Supports ReadCD() */
    .cd_event          = 0U,
    .wp_state          = 0U,             /**< microSD has no WP switch */
    .vdd               = 1U,             /**< Supports 3.3 V */
    .vdd_1v8           = 0U,             /**< No external 1.8 V transceiver */
    .vccq              = 0U,
    .vccq_1v8          = 0U,
    .vccq_1v2          = 0U,
    .data_width_4      = 1U,             /**< 4-bit bus */
    .data_width_8      = 0U,
    .data_width_4_ddr  = 0U,
    .data_width_8_ddr  = 0U,
    .high_speed        = 0U,             /**< High-Speed (50 MHz at 3.3 V) support */
    .uhs_signaling     = 0U,
    .uhs_tuning        = 0U,
    .uhs_driver_type_a = 0U,
    .uhs_driver_type_c = 0U,
    .uhs_driver_type_d = 0U,
    .sdio_interrupt    = 0U,
    .read_wait         = 0U,
    .suspend_resume    = 0U,
    .ccs               = 0U,
    .ccs_timeout       = 0U,
    .reserved          = 0U
};

/** @brief Driver internal state and context structure. */
typedef struct {
    ARM_MCI_SignalEvent_t cb_event;
    ARM_MCI_STATUS        status;
    bool                  initialized;
    bool                  powered;
    uint32_t              data_timeout_cycles;

    /* Current command context */
    uint32_t             *resp_ptr;
    uint32_t              cmd_flags;
    bool                  wait_r1b;

    /* Current data transfer context */
    uint8_t              *user_rx_dst;
    uint32_t              xfer_bytes;
    bool                  rx_use_bounce;
    bool                  rx_dcache_inval;
} mci_ctrl_t;

/** @brief Static instance of the MCI driver control block. */
static mci_ctrl_t s_mci;

/**
 * @brief   Initializes the Card Detect (CD) GPIO pin if enabled.
 */
static void mci_cd_gpio_init(void)
{
#if (MCI_USE_CD_PIN != 0U)
    LL_AHB4_GRP1_EnableClock(LL_AHB4_GRP1_PERIPH_GPIOD);
    LL_GPIO_InitTypeDef gpio = {0};
    gpio.Pin  = MCI_CD_PIN;
    gpio.Mode = LL_GPIO_MODE_INPUT;
    gpio.Pull = (MCI_CD_ACTIVE_LOW != 0U) ? LL_GPIO_PULL_UP : LL_GPIO_PULL_DOWN;
    LL_GPIO_Init(MCI_CD_PORT, &gpio);
#endif
}

/**
 * @brief   Computes the base-2 logarithm of a power-of-two value.
 * @param   val Input value (must be a non-zero power of two).
 * @return  log2(val), or 0xFFU if @p val is zero or not a power of two.
 */
static uint32_t mci_log2_pow2(uint32_t val)
{
    uint32_t n = 0U;
    if ((val == 0U) || ((val & (val - 1U)) != 0U)) {
        return 0xFFU;
    }
    while (val > 1U) {
        val >>= 1U;
        n++;
    }
    return n;
}

/**
 * @brief   Checks whether a pointer is 32-byte aligned.
 * @param   ptr Pointer to check.
 * @return  true if 32-byte aligned, false otherwise.
 */
static bool mci_is_32b_aligned(const void *ptr)
{
    return (((uint32_t)ptr & 0x1FUL) == 0U);
}

/**
 * @brief   Checks whether an address resides in DTCM or ITCM memory.
 * @param   ptr Pointer to check.
 * @return  true if the address is in DTCM/ITCM, false otherwise.
 */
static bool mci_is_dtcm_or_itcm(const void *ptr)
{
    uint32_t a = (uint32_t)ptr;
    return (a < 0x24000000UL); /* DTCM = 0x20000000, ITCM = 0x00000000 */
}

/**
 * @brief   SDMMC1 interrupt handler for ARM_DRIVER_MCI.
 */
static void mci_irq_handler(void)
{
    uint32_t sta    = SDMMC_LL_INSTANCE->STA;
    uint32_t mask   = SDMMC_LL_INSTANCE->MASK;
    uint32_t active = sta & mask;
    uint32_t event  = 0U;

    /* --- 1. Command completion handling --- */
    if ((active & MCI_CMD_IRQ_MASK) != 0U) {
        SDMMC_LL_INSTANCE->MASK &= ~MCI_CMD_IRQ_MASK;
        SDMMC_LL_INSTANCE->ICR   = (active & MCI_CMD_IRQ_MASK);

        if ((active & SDMMC_STA_CTIMEOUT) != 0U) {
            s_mci.status.command_active  = 0U;
            s_mci.status.command_timeout = 1U;
            event |= ARM_MCI_EVENT_COMMAND_TIMEOUT;
        } else if ((active & SDMMC_STA_CCRCFAIL) != 0U) {
            /* With WAITRESP=10 CCRCFAIL does not occur, so this is a genuine CRC error */
            if (s_mci.resp_ptr != NULL) {
                s_mci.resp_ptr[0] = SDMMC_LL_INSTANCE->RESP1;
            }
            s_mci.status.command_active = 0U;
            s_mci.status.command_error  = 1U;
            event |= ARM_MCI_EVENT_COMMAND_ERROR;
        } else if ((active & (SDMMC_STA_CMDREND | SDMMC_STA_CMDSENT)) != 0U) {
            if (s_mci.resp_ptr != NULL) {
                if ((s_mci.cmd_flags & ARM_MCI_RESPONSE_Msk) == ARM_MCI_RESPONSE_LONG) {
                    /* In Driver_MCI, is R2 response expected [0..3] from LSW to MSW or vice versa?
                       Note: Per the CMSIS-Driver MCI specification:
                       response[0] = bits [31:0], response[1] = bits [63:32],
                       response[2] = bits [95:64], response[3] = bits [127:96]! */
                    s_mci.resp_ptr[3] = SDMMC_LL_INSTANCE->RESP1;
                    s_mci.resp_ptr[2] = SDMMC_LL_INSTANCE->RESP2;
                    s_mci.resp_ptr[1] = SDMMC_LL_INSTANCE->RESP3;
                    s_mci.resp_ptr[0] = SDMMC_LL_INSTANCE->RESP4;
                } else if ((s_mci.cmd_flags & ARM_MCI_RESPONSE_Msk) != ARM_MCI_RESPONSE_NONE) {
                    s_mci.resp_ptr[0] = SDMMC_LL_INSTANCE->RESP1;
                }
            }

            /* Check R1b Busy on the SDMMC_D0 line */
            if (s_mci.wait_r1b) {
                SDMMC_LL_INSTANCE->ICR = SDMMC_ICR_BUSYD0ENDC | SDMMC_ICR_DTIMEOUTC;

                if ((SDMMC_LL_INSTANCE->STA & SDMMC_STA_BUSYD0) != 0U) {
                    SDMMC_LL_INSTANCE->MASK |= MCI_BUSY_IRQ_MASK;
                } else {
                    s_mci.wait_r1b = false;
                    s_mci.status.command_active = 0U;
                    event |= ARM_MCI_EVENT_COMMAND_COMPLETE;
                }
            } else {
                s_mci.status.command_active = 0U;
                event |= ARM_MCI_EVENT_COMMAND_COMPLETE;
            }
        }
    }

    /* --- 2. Busy end handling after R1b response --- */
    if ((active & MCI_BUSY_IRQ_MASK) != 0U) {
        if (s_mci.wait_r1b) {
            SDMMC_LL_INSTANCE->MASK &= ~MCI_BUSY_IRQ_MASK;
            SDMMC_LL_INSTANCE->ICR   = (active & MCI_BUSY_IRQ_MASK);
            s_mci.wait_r1b = false;
            s_mci.status.command_active = 0U;

            if ((active & SDMMC_STA_DTIMEOUT) != 0U) {
                s_mci.status.command_timeout = 1U;
                event |= ARM_MCI_EVENT_COMMAND_TIMEOUT;
            } else {
                event |= ARM_MCI_EVENT_COMMAND_COMPLETE;
            }
        }
    }

    /* --- 3. Data transfer completion / error handling --- */
    if ((active & MCI_DATA_IRQ_MASK) != 0U) {
        SDMMC_LL_INSTANCE->MASK &= ~MCI_DATA_IRQ_MASK;
        SDMMC_LL_INSTANCE->ICR   = (active & MCI_DATA_IRQ_MASK);

        bool idma_err = ((sta & SDMMC_STA_IDMATE) != 0U);
        if (idma_err) {
            SDMMC_LL_INSTANCE->ICR = SDMMC_ICR_IDMATEC;
        }

        SDMMC_LL_INSTANCE->IDMACTRL = 0U;
        SDMMC_LL_INSTANCE->DCTRL    = 0U;
        s_mci.status.transfer_active = 0U;

        if (idma_err || ((active & (SDMMC_STA_DCRCFAIL | SDMMC_STA_TXUNDERR | SDMMC_STA_RXOVERR)) != 0U)) {
            s_mci.rx_use_bounce   = false;
            s_mci.rx_dcache_inval = false;
            s_mci.status.transfer_error = 1U;
            event |= ARM_MCI_EVENT_TRANSFER_ERROR;
        } else if ((active & SDMMC_STA_DTIMEOUT) != 0U) {
            s_mci.rx_use_bounce   = false;
            s_mci.rx_dcache_inval = false;
            s_mci.status.transfer_timeout = 1U;
            event |= ARM_MCI_EVENT_TRANSFER_TIMEOUT;
        } else if ((active & SDMMC_STA_DATAEND) != 0U) {
            if (s_mci.rx_use_bounce) {
                memcpy(s_mci.user_rx_dst, sdmmc_ll_get_dma_nc_buf(), s_mci.xfer_bytes);
                s_mci.rx_use_bounce = false;
            } else if (s_mci.rx_dcache_inval) {
                SCB_InvalidateDCache_by_Addr((uint32_t *)s_mci.user_rx_dst, (int32_t)s_mci.xfer_bytes);
                s_mci.rx_dcache_inval = false;
            }
            event |= ARM_MCI_EVENT_TRANSFER_COMPLETE;
        }
    }

    if ((event != 0U) && (s_mci.cb_event != NULL)) {
        s_mci.cb_event(event);
    }
}

/* ============================================================================
 * ARM_DRIVER_MCI IMPLEMENTATION
 * ==========================================================================*/

/**
 * @brief   Get driver version.
 * @return  ARM_DRIVER_VERSION structure.
 */
static ARM_DRIVER_VERSION MCI_GetVersion(void)
{
    return s_driver_version;
}

/**
 * @brief   Get driver capabilities.
 * @return  ARM_MCI_CAPABILITIES structure.
 */
static ARM_MCI_CAPABILITIES MCI_GetCapabilities(void)
{
    return s_driver_capabilities;
}

/**
 * @brief   Initialize the MCI interface.
 * @param   cb_event Pointer to ARM_MCI_SignalEvent callback function.
 * @return  Execution status (ARM_DRIVER_OK).
 */
static int32_t MCI_Initialize(ARM_MCI_SignalEvent_t cb_event)
{
    if (s_mci.initialized) {
        return ARM_DRIVER_OK;
    }
    memset(&s_mci, 0, sizeof(s_mci));
    s_mci.cb_event            = cb_event;
    s_mci.data_timeout_cycles = 0x00FFFFFFUL;

    mci_cd_gpio_init();
    sdmmc_ll_set_irq_callback(mci_irq_handler);
    s_mci.initialized = true;
    return ARM_DRIVER_OK;
}

/**
 * @brief   De-initialize the MCI interface.
 * @return  Execution status (ARM_DRIVER_OK).
 */
static int32_t MCI_Uninitialize(void)
{
    sdmmc_ll_set_irq_callback(NULL);
    sdmmc_ll_deinit();
    memset(&s_mci, 0, sizeof(s_mci));
    return ARM_DRIVER_OK;
}

/**
 * @brief   Control MCI interface power state.
 * @param   state Power state (ARM_POWER_OFF, ARM_POWER_FULL, ARM_POWER_LOW).
 * @return  Execution status.
 */
static int32_t MCI_PowerControl(ARM_POWER_STATE state)
{
    switch (state) {
        case ARM_POWER_OFF:
            sdmmc_ll_deinit();
            s_mci.powered = false;
            memset(&s_mci.status, 0, sizeof(s_mci.status));
            return ARM_DRIVER_OK;

        case ARM_POWER_FULL:
            if (!s_mci.initialized) {
                return ARM_DRIVER_ERROR;
            }
            sdmmc_ll_init();
            s_mci.powered = true;
            return ARM_DRIVER_OK;

        case ARM_POWER_LOW:
        default:
            return ARM_DRIVER_ERROR_UNSUPPORTED;
    }
}

/**
 * @brief   Set the VCCQ/VDD card power supply voltage.
 * @param   voltage Power supply level.
 * @return  Execution status.
 */
static int32_t MCI_CardPower(uint32_t voltage)
{
    if (!s_mci.powered) {
        return ARM_DRIVER_ERROR;
    }
    if (voltage == ARM_MCI_POWER_VDD_3V3) {
        return ARM_DRIVER_OK;
    }
    if (voltage == ARM_MCI_POWER_VDD_OFF) {
        SDMMC_LL_INSTANCE->POWER = 0U;
        return ARM_DRIVER_OK;
    }
    return ARM_DRIVER_ERROR_UNSUPPORTED;
}

/**
 * @brief   Read Card Detect (CD) state.
 * @return  1 if card is detected, 0 otherwise.
 */
static int32_t  MCI_ReadCD(void)
{
#if (MCI_USE_CD_PIN != 0U)
    uint32_t pin_state = LL_GPIO_IsInputPinSet(MCI_CD_PORT, MCI_CD_PIN);
    #if (MCI_CD_ACTIVE_LOW != 0U)
        return (pin_state == 0U) ? 1U : 0U;
    #else
        return (pin_state != 0U) ? 1U : 0U;
    #endif
#else
    return 1U;
#endif
}

/**
 * @brief   Read Write Protect (WP) state.
 * @return  Always returns 0 (not write-protected).
 */
static int32_t MCI_ReadWP(void)
{
    return 0; /* microSD has no mechanical WP switch */
}

/**
 * @brief   Send a command to the card and get the response.
 * @param   cmd      Command index.
 * @param   arg      Command argument.
 * @param   flags    Command flags (response type, data transfer, etc.).
 * @param   response Pointer to buffer for storing the response.
 * @return  Execution status.
 */
static int32_t MCI_SendCommand(uint32_t cmd, uint32_t arg, uint32_t flags, uint32_t *response)
{
    if (!s_mci.powered) {
        return ARM_DRIVER_ERROR;
    }
    if (s_mci.status.command_active != 0U) {
        return ARM_DRIVER_ERROR_BUSY;
    }

    uint32_t waitresp = 0U;
    bool wait_r1b = false;

    switch (flags & ARM_MCI_RESPONSE_Msk) {
        case ARM_MCI_RESPONSE_NONE:
            waitresp = 0U;
            break;
        case ARM_MCI_RESPONSE_SHORT:
            waitresp = ((flags & ARM_MCI_RESPONSE_CRC) != 0U) ? 1U : 2U; /* 1=CRC, 2=NoCRC(R3) */
            break;
        case ARM_MCI_RESPONSE_SHORT_BUSY:
            waitresp = ((flags & ARM_MCI_RESPONSE_CRC) != 0U) ? 1U : 2U;
            wait_r1b = true;
            break;
        case ARM_MCI_RESPONSE_LONG:
            waitresp = 3U;
            break;
        default:
            return ARM_DRIVER_ERROR_PARAMETER;
    }

    s_mci.resp_ptr  = response;
    s_mci.cmd_flags = flags;
    s_mci.wait_r1b  = wait_r1b;

    s_mci.status.command_active  = 1U;
    s_mci.status.command_error   = 0U;
    s_mci.status.command_timeout = 0U;

    /* Clear command flags and configure DTIMER for R1b */
    SDMMC_LL_INSTANCE->ICR = SDMMC_ICR_CCRCFAILC | SDMMC_ICR_CTIMEOUTC |
                             SDMMC_ICR_CMDRENDC  | SDMMC_ICR_CMDSENTC  |
                             SDMMC_ICR_BUSYD0ENDC;
    if (wait_r1b && ((SDMMC_LL_INSTANCE->STA & SDMMC_STA_DPSMACT) == 0U)) {
        SDMMC_LL_INSTANCE->DTIMER = s_mci.data_timeout_cycles;
    }

    uint32_t cmd_reg = (cmd & SDMMC_CMD_CMDINDEX_Msk) |
                       (waitresp << SDMMC_CMD_WAITRESP_Pos) |
                       SDMMC_CMD_CPSMEN;
    if ((flags & ARM_MCI_TRANSFER_DATA) != 0U) {
        cmd_reg |= SDMMC_CMD_CMDTRANS;
    }
    if ((cmd == 12U) && ((SDMMC_LL_INSTANCE->STA & SDMMC_STA_DPSMACT) != 0U)) {
        cmd_reg |= SDMMC_CMD_CMDSTOP;
    }

    SDMMC_LL_INSTANCE->MASK |= MCI_CMD_IRQ_MASK;
    SDMMC_LL_INSTANCE->ARG   = arg;
    SDMMC_LL_INSTANCE->CMD   = cmd_reg;
    __DSB();
    for (volatile uint32_t i = 0U; i < 24U; i++) {
        __NOP();
    }

    return ARM_DRIVER_OK;
}

/**
 * @brief   Setup read or write transfer operation.
 * @param   data        Pointer to data buffer to read/write.
 * @param   block_count Number of blocks to transfer.
 * @param   block_size  Size of a single block in bytes.
 * @param   mode        Transfer mode flags.
 * @return  Execution status.
 */
static int32_t MCI_SetupTransfer(uint8_t *data, uint32_t block_count, uint32_t block_size, uint32_t mode)
{
    if (!s_mci.powered || (data == NULL) || (block_count == 0U)) {
        return ARM_DRIVER_ERROR_PARAMETER;
    }
    if (s_mci.status.transfer_active != 0U) {
        return ARM_DRIVER_ERROR_BUSY;
    }

    uint32_t dblock_n = mci_log2_pow2(block_size);
    if (dblock_n > 14U) {
        return ARM_DRIVER_ERROR_PARAMETER;
    }

    uint32_t total_bytes = block_count * block_size;
    bool is_read = ((mode & ARM_MCI_TRANSFER_WRITE) == 0U);
    void *dma_addr = NULL;

    s_mci.rx_use_bounce   = false;
    s_mci.rx_dcache_inval = false;
    s_mci.user_rx_dst     = data;
    s_mci.xfer_bytes      = total_bytes;

    if (sdmmc_ll_is_nc_dma_addr(data)) {
        /* 1. Buffer is already in non-cacheable AXI SRAM (MPU Region 1) -> zero-copy */
        dma_addr = data;
    } else if (total_bytes <= SDMMC_LL_NC_DMA_BUF_SIZE) {
        /* 2. Up to 16 KB from any memory -> bounce through the non-cacheable buffer */
        /* Changed: bounce branch now precedes the Clean/Invalidate branch */
        uint8_t *nc_buf = sdmmc_ll_get_dma_nc_buf();
        if (!is_read) {
            memcpy(nc_buf, data, total_bytes);
        } else {
            s_mci.rx_use_bounce = true;
        }
        dma_addr = nc_buf;
    } else if (!mci_is_dtcm_or_itcm(data) && mci_is_32b_aligned(data) && ((total_bytes & 0x1FUL) == 0U)) {
        /* 3. Large (>16 KB) 32-byte aligned buffers in cacheable SRAM -> clean/invalidate + zero-copy */
        if (is_read) {
            SCB_CleanInvalidateDCache_by_Addr((uint32_t *)data, (int32_t)total_bytes);
            s_mci.rx_dcache_inval = true;
        } else {
            SCB_CleanDCache_by_Addr((uint32_t *)data, (int32_t)total_bytes);
        }
        dma_addr = data;
    } else {
        return ARM_DRIVER_ERROR_UNSUPPORTED;
    }

    s_mci.status.transfer_active  = 1U;
    s_mci.status.transfer_error   = 0U;
    s_mci.status.transfer_timeout = 0U;

    SDMMC_LL_INSTANCE->MASK &= ~MCI_DATA_IRQ_MASK;
    SDMMC_LL_INSTANCE->ICR   = SDMMC_ICR_DATAENDC  | SDMMC_ICR_DCRCFAILC |
                               SDMMC_ICR_DTIMEOUTC | SDMMC_ICR_TXUNDERRC |
                               SDMMC_ICR_RXOVERRC  | SDMMC_ICR_DABORTC   |
                               SDMMC_ICR_IDMATEC;

    SDMMC_LL_INSTANCE->DTIMER    = s_mci.data_timeout_cycles;
    SDMMC_LL_INSTANCE->DLEN      = total_bytes;
    SDMMC_LL_INSTANCE->IDMABASE0 = (uint32_t)dma_addr;
    SDMMC_LL_INSTANCE->IDMACTRL  = SDMMC_IDMA_IDMAEN;
    SDMMC_LL_INSTANCE->MASK     |= MCI_DATA_IRQ_MASK;

    uint32_t dctrl = (dblock_n << SDMMC_DCTRL_DBLOCKSIZE_Pos);
    if (is_read) {
        dctrl |= SDMMC_DCTRL_DTDIR;
    }
    if ((mode & ARM_MCI_TRANSFER_STREAM) != 0U) {
        dctrl |= (2UL << SDMMC_DCTRL_DTMODE_Pos); /* Stream mode */
    }
    SDMMC_LL_INSTANCE->DCTRL = dctrl;

    return ARM_DRIVER_OK;
}

/**
 * @brief   Abort current read/write data transfer.
 * @return  Execution status (ARM_DRIVER_OK).
 */
static int32_t MCI_AbortTransfer(void)
{
    SDMMC_LL_INSTANCE->MASK &= ~(MCI_CMD_IRQ_MASK | MCI_BUSY_IRQ_MASK | MCI_DATA_IRQ_MASK);

    if ((SDMMC_LL_INSTANCE->STA & SDMMC_STA_DPSMACT) != 0U) {
        /* Send CMD12 with CMDSTOP=1 synchronously to return DPSM to Idle */
        uint32_t resp = 0U;
        (void)sdmmc_ll_send_cmd(12U, 0U, SDMMC_RESP_R1B, false, true, &resp, 100U);
    }

    SDMMC_LL_INSTANCE->IDMACTRL = 0U;
    SDMMC_LL_INSTANCE->DCTRL    = 0U;
    SDMMC_LL_INSTANCE->ICR      = SDMMC_ICR_DATAENDC | SDMMC_ICR_DCRCFAILC |
                                  SDMMC_ICR_DTIMEOUTC| SDMMC_ICR_TXUNDERRC |
                                  SDMMC_ICR_RXOVERRC | SDMMC_ICR_DABORTC   |
                                  SDMMC_ICR_IDMATEC  | SDMMC_ICR_BUSYD0ENDC;

    s_mci.wait_r1b                = false;
    s_mci.rx_use_bounce           = false;
    s_mci.rx_dcache_inval         = false;
    s_mci.status.command_active   = 0U;
    s_mci.status.transfer_active  = 0U;

    return ARM_DRIVER_OK;
}

/**
 * @brief   Control MCI interface settings.
 * @param   control Operation to configure.
 * @param   arg     Argument of operation.
 * @return  Execution status (or actual bus speed for ARM_MCI_BUS_SPEED).
 */
static int32_t MCI_Control(uint32_t control, uint32_t arg)
{
    if (!s_mci.powered) {
        return ARM_DRIVER_ERROR;
    }

    switch (control) {
        case ARM_MCI_BUS_SPEED: {
            uint32_t actual = sdmmc_ll_set_bus_clock(arg);
            return (actual > 0U) ? (int32_t)actual : ARM_DRIVER_ERROR;
        }

        case ARM_MCI_BUS_SPEED_MODE:
            if (arg == ARM_MCI_BUS_DEFAULT_SPEED) {
                (void)sdmmc_ll_set_bus_clock(SDMMC_LL_DS_CLK_HZ);
                return ARM_DRIVER_OK;
            }
            if (arg == ARM_MCI_BUS_HIGH_SPEED) {
                (void)sdmmc_ll_set_bus_clock(SDMMC_LL_HS_CLK_HZ);
                return ARM_DRIVER_OK;
            }
            return ARM_DRIVER_ERROR_UNSUPPORTED;

        case ARM_MCI_BUS_CMD_MODE:
            if ((arg == ARM_MCI_BUS_CMD_PUSH_PULL) || (arg == ARM_MCI_BUS_CMD_OPEN_DRAIN)) {
                return ARM_DRIVER_OK;
            }
            return ARM_DRIVER_ERROR_UNSUPPORTED;

        case ARM_MCI_BUS_DATA_WIDTH:
            if (arg == ARM_MCI_BUS_DATA_WIDTH_1) {
                return (sdmmc_ll_set_bus_width(1U) == SDMMC_LL_OK) ? ARM_DRIVER_OK : ARM_DRIVER_ERROR;
            }
            if (arg == ARM_MCI_BUS_DATA_WIDTH_4) {
                return (sdmmc_ll_set_bus_width(4U) == SDMMC_LL_OK) ? ARM_DRIVER_OK : ARM_DRIVER_ERROR;
            }
            return ARM_DRIVER_ERROR_UNSUPPORTED;

        case ARM_MCI_CONTROL_CLOCK_IDLE: {
            uint32_t clkcr = SDMMC_LL_INSTANCE->CLKCR;
            if (arg != 0U) {
                clkcr |= SDMMC_CLKCR_PWRSAV;
            } else {
                clkcr &= ~SDMMC_CLKCR_PWRSAV;
            }
            SDMMC_LL_INSTANCE->CLKCR = clkcr;
            return ARM_DRIVER_OK;
        }

        case ARM_MCI_DATA_TIMEOUT:
            s_mci.data_timeout_cycles = (arg > 100U) ? arg : 100U;
            return ARM_DRIVER_OK;

        case ARM_MCI_CONTROL_RESET:
            return MCI_AbortTransfer();

        default:
            return ARM_DRIVER_ERROR_UNSUPPORTED;
    }
}

/**
 * @brief   Get current MCI status.
 * @return  ARM_MCI_STATUS structure.
 */
static ARM_MCI_STATUS MCI_GetStatus(void)
{
    return s_mci.status;
}

/** @brief Exported driver searched by Keil File System (MC0 -> Driver #0). */
ARM_DRIVER_MCI Driver_MCI0 = {
    MCI_GetVersion,
    MCI_GetCapabilities,
    MCI_Initialize,
    MCI_Uninitialize,
    MCI_PowerControl,
    MCI_CardPower,
    MCI_ReadCD,
    MCI_ReadWP,
    MCI_SendCommand,
    MCI_SetupTransfer,
    MCI_AbortTransfer,
    MCI_Control,
    MCI_GetStatus
};






/*
static void mci_irq_handler(void)
{
    uint32_t sta    = SDMMC_LL_INSTANCE->STA;
    uint32_t mask   = SDMMC_LL_INSTANCE->MASK;
    uint32_t active = sta & mask;
    uint32_t event  = 0U;

    if ((active & MCI_CMD_IRQ_MASK) != 0U) {
        SDMMC_LL_INSTANCE->MASK &= ~MCI_CMD_IRQ_MASK;
        SDMMC_LL_INSTANCE->ICR   = (active & MCI_CMD_IRQ_MASK);

        if ((active & SDMMC_STA_CTIMEOUT) != 0U) {
            s_mci.status.command_active  = 0U;
            s_mci.status.command_timeout = 1U;
            event |= ARM_MCI_EVENT_COMMAND_TIMEOUT;
        } else if ((active & SDMMC_STA_CCRCFAIL) != 0U) {
            if (s_mci.resp_ptr != NULL) {
                s_mci.resp_ptr[0] = SDMMC_LL_INSTANCE->RESP1;
            }
            s_mci.status.command_active = 0U;
            s_mci.status.command_error  = 1U;
            event |= ARM_MCI_EVENT_COMMAND_ERROR;
        } else if ((active & (SDMMC_STA_CMDREND | SDMMC_STA_CMDSENT)) != 0U) {
            if (s_mci.resp_ptr != NULL) {
                if ((s_mci.cmd_flags & ARM_MCI_RESPONSE_Msk) == ARM_MCI_RESPONSE_LONG) {
                    
                    s_mci.resp_ptr[3] = SDMMC_LL_INSTANCE->RESP1;
                    s_mci.resp_ptr[2] = SDMMC_LL_INSTANCE->RESP2;
                    s_mci.resp_ptr[1] = SDMMC_LL_INSTANCE->RESP3;
                    s_mci.resp_ptr[0] = SDMMC_LL_INSTANCE->RESP4;
                } else if ((s_mci.cmd_flags & ARM_MCI_RESPONSE_Msk) != ARM_MCI_RESPONSE_NONE) {
                    s_mci.resp_ptr[0] = SDMMC_LL_INSTANCE->RESP1;
                }
            }

            if (s_mci.wait_r1b && ((SDMMC_LL_INSTANCE->STA & SDMMC_STA_BUSYD0) != 0U)) {
                SDMMC_LL_INSTANCE->ICR   = SDMMC_ICR_BUSYD0ENDC | SDMMC_ICR_DTIMEOUTC;
                SDMMC_LL_INSTANCE->MASK |= MCI_BUSY_IRQ_MASK;
            } else {
                s_mci.wait_r1b = false;
                s_mci.status.command_active = 0U;
                event |= ARM_MCI_EVENT_COMMAND_COMPLETE;
            }
        }
    }

    if ((active & MCI_BUSY_IRQ_MASK) != 0U) {
        if (s_mci.wait_r1b) {
            SDMMC_LL_INSTANCE->MASK &= ~MCI_BUSY_IRQ_MASK;
            SDMMC_LL_INSTANCE->ICR   = (active & MCI_BUSY_IRQ_MASK);
            s_mci.wait_r1b = false;
            s_mci.status.command_active = 0U;

            if ((active & SDMMC_STA_DTIMEOUT) != 0U) {
                s_mci.status.command_timeout = 1U;
                event |= ARM_MCI_EVENT_COMMAND_TIMEOUT;
            } else {
                event |= ARM_MCI_EVENT_COMMAND_COMPLETE;
            }
        }
    }

    if ((active & MCI_DATA_IRQ_MASK) != 0U) {
        SDMMC_LL_INSTANCE->MASK &= ~MCI_DATA_IRQ_MASK;
        SDMMC_LL_INSTANCE->ICR   = (active & MCI_DATA_IRQ_MASK);

        bool idma_err = ((sta & SDMMC_STA_IDMATE) != 0U);
        if (idma_err) {
            SDMMC_LL_INSTANCE->ICR = SDMMC_ICR_IDMATEC;
        }

        SDMMC_LL_INSTANCE->IDMACTRL = 0U;
        SDMMC_LL_INSTANCE->DCTRL    = 0U;
        s_mci.status.transfer_active = 0U;

        if (idma_err || ((active & (SDMMC_STA_DCRCFAIL | SDMMC_STA_TXUNDERR | SDMMC_STA_RXOVERR)) != 0U)) {
            s_mci.rx_use_bounce   = false;
            s_mci.rx_dcache_inval = false;
            s_mci.status.transfer_error = 1U;
            event |= ARM_MCI_EVENT_TRANSFER_ERROR;
        } else if ((active & SDMMC_STA_DTIMEOUT) != 0U) {
            s_mci.rx_use_bounce   = false;
            s_mci.rx_dcache_inval = false;
            s_mci.status.transfer_timeout = 1U;
            event |= ARM_MCI_EVENT_TRANSFER_TIMEOUT;
        } else if ((active & SDMMC_STA_DATAEND) != 0U) {
            if (s_mci.rx_use_bounce) {
                memcpy(s_mci.user_rx_dst, sdmmc_ll_get_dma_nc_buf(), s_mci.xfer_bytes);
                s_mci.rx_use_bounce = false;
            } else if (s_mci.rx_dcache_inval) {
                SCB_InvalidateDCache_by_Addr((uint32_t *)s_mci.user_rx_dst, (int32_t)s_mci.xfer_bytes);
                s_mci.rx_dcache_inval = false;
            }
            event |= ARM_MCI_EVENT_TRANSFER_COMPLETE;
        }
    }

    if ((event != 0U) && (s_mci.cb_event != NULL)) {
        s_mci.cb_event(event);
    }
}

*/