#ifndef SD_CARD_H
#define SD_CARD_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "sdmmc_ll.h"

typedef enum {
    SD_TYPE_UNKNOWN = 0,
    SD_TYPE_SDSC_V1,       /* Standard Capacity <= 2 GB, SD v1.x (байтовая адресация) */
    SD_TYPE_SDSC_V2,       /* Standard Capacity <= 2 GB, SD v2.0 (байтовая адресация) */
    SD_TYPE_SDHC_SDXC,     /* High / Extended Capacity > 2 GB (блочная адресация) */
    SD_TYPE_SDIO_UNSUPP    /* Обнаружена SDIO-карта (не поддерживается этим драйвером) */
} sd_card_type_t;

typedef enum {
    SD_OK = 0,
    SD_ERR_NO_CARD,        /* Карта не отвечает на CMD0/ACMD41 */
    SD_ERR_UNSUPPORTED,    /* Неподдерживаемое напряжение / SDIO / MMC */
    SD_ERR_CMD_FAIL,       /* Ошибка команды или CRC */
    SD_ERR_CARD_STATUS,    /* Карта вернула флаг ошибки в R1 */
    SD_ERR_TIMEOUT,        /* Таймаут инициализации (> 1 сек на ACMD41) */
    SD_ERR_DATA_FAIL,      /* Ошибка CRC/FIFO/IDMA при передаче блока */
    SD_ERR_PARAM,           /* Некорректный параметр */
    SD_DFLT                 //default state
} sd_status_t;

typedef struct {
    uint8_t  mid;          /* Manufacturer ID */
    char     oid[3];       /* OEM/Application ID (2 ASCII + '\0') */
    char     pnm[6];       /* Product Name (5 ASCII + '\0') */
    uint8_t  prv;          /* Product Revision (BCD) */
    uint32_t psn;          /* Product Serial Number */
    uint16_t mdt_year;     /* Год выпуска */
    uint8_t  mdt_month;    /* Месяц выпуска */
} sd_cid_t;

typedef struct {
    uint8_t  csd_ver;      /* 0 = CSD v1.0 (SDSC), 1 = CSD v2.0 (SDHC/SDXC) */
    uint8_t  tran_speed;   /* Код макс. скорости шины из CSD */
    uint32_t block_size;   /* Базовый размер блока (512) */
    uint32_t sector_count; /* Общее число 512-байтных секторов */
    uint64_t capacity_bytes;
} sd_csd_t;

typedef struct {
    bool           initialized;
    sd_card_type_t type;
    uint16_t       rca;            /* Relative Card Address */
    uint32_t       ocr;            /* Регистр OCR */
    uint8_t        bus_width;      /* Текущая ширина (1 или 4) */
    uint32_t       bus_clock_hz;   /* Текущая частота SDMMC_CK */
    uint32_t       last_r1_status; /* Последний R1 статус карты */
    uint32_t       raw_cid[4];
    uint32_t       raw_csd[4];
    sd_cid_t       cid;
    sd_csd_t       csd;
} sd_card_info_t;

sd_status_t sd_card_init(__IO sd_card_info_t *info);


sd_status_t sd_card_read_blocks(const sd_card_info_t *info,
                                uint32_t sector,
                                uint32_t count,
                                uint8_t *buf);

sd_status_t sd_card_write_blocks(const sd_card_info_t *info,
                                 uint32_t sector,
                                 uint32_t count,
                                 const uint8_t *buf);

/* Безопасный самотест: читает сектор 0 (MBR), а затем проверяет запись/чтение
   последнего сектора с полным восстановлением его исходного содержимого! */
sd_status_t sd_card_self_test(const sd_card_info_t *info,
                              bool test_write,
                              uint16_t *out_mbr_sig);

#ifdef __cplusplus
}
#endif

#endif /* SD_CARD_H */