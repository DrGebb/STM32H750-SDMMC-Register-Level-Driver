#ifndef SDMMC_LL_H
#define SDMMC_LL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "stm32h7xx.h"
#include "stm32h7xx_ll_bus.h"
#include "stm32h7xx_ll_rcc.h"
#include "stm32h7xx_ll_gpio.h"
#include "cmsis_os2.h"

/* ============================================================================
 * КОНФИГУРАЦИЯ (можно менять под железо через #define)
 * ==========================================================================*/
#define SDMMC_LL_INSTANCE              SDMMC1
#define SDMMC_LL_IRQn                  SDMMC1_IRQn
#define SDMMC_LL_RCC_CLKSOURCE         LL_RCC_SDMMC_CLKSOURCE_PLL1Q

/* Частоты системы и шины SDMMC */
#define SDMMC_LL_HCLK_HZ               150000000UL  /* HCLK = 150 МГц */
#define SDMMC_LL_KER_CLK_HZ            100000000UL  /* PLL1Q = 100 МГц */

#define SDMMC_LL_INIT_CLK_HZ           400000UL     /* <= 400 кГц для инициализации */
#define SDMMC_LL_DS_CLK_HZ             25000000UL   /* 25 МГц Default Speed */
#define SDMMC_LL_HS_CLK_HZ             50000000UL   /* 50 МГц High Speed */

/* Внутренние подтяжки Pull-Up на CMD и D0..D3 (1 - вкл, 0 - только внешние) */
#define SDMMC_LL_ENABLE_PULLUPS        1U

/* Поведение шины по умолчанию */
#define SDMMC_LL_USE_HWFC              1U  /* 1 = Hardware Flow Control вкл (рекоменд. для DS/HS) */
#define SDMMC_LL_USE_NEGEDGE           1U  /* 1 = выдача CMD/D на спадающем фронте SDMMC_CK */
#define SDMMC_LL_USE_PWRSAV            0U  /* 0 = клок постоянный (удобно при отладке); 1 = авто-стоп */

/* Пины SDMMC1: PC8..PC12, PD2 (AF12) */
#define SDMMC_LL_D0_PORT               GPIOC
#define SDMMC_LL_D0_PIN                LL_GPIO_PIN_8
#define SDMMC_LL_D1_PORT               GPIOC
#define SDMMC_LL_D1_PIN                LL_GPIO_PIN_9
#define SDMMC_LL_D2_PORT               GPIOC
#define SDMMC_LL_D2_PIN                LL_GPIO_PIN_10
#define SDMMC_LL_D3_PORT               GPIOC
#define SDMMC_LL_D3_PIN                LL_GPIO_PIN_11
#define SDMMC_LL_CK_PORT               GPIOC
#define SDMMC_LL_CK_PIN                LL_GPIO_PIN_12
#define SDMMC_LL_CMD_PORT              GPIOD
#define SDMMC_LL_CMD_PIN               LL_GPIO_PIN_2
#define SDMMC_LL_GPIO_AF               LL_GPIO_AF_12

/* Границы некешируемой области AXI SRAM (совпадают с MPU Region 1 и .sct) */
#define SDMMC_LL_NC_REGION_BASE        0x24078000UL
#define SDMMC_LL_NC_REGION_SIZE        0x00008000UL  /* 32 КБ */
#define SDMMC_LL_NC_DMA_BUF_SIZE       16384U          /* Буфер под 16 КБ = 32 сектора */

/* Задержки на базе Keil RTX5 (вызывать из потока RTOS!) */
#define SDMMC_LL_DELAY_MS(ms)          osDelay(ms)
#define SDMMC_LL_GET_TICK_MS()         osKernelGetTickCount() /* При tick = 1 мс (1000 Гц) */

/* Таймаут по умолчанию для команд и R1b busy */
#define SDMMC_LL_CMD_TIMEOUT_MS        50U
#define SDMMC_LL_BUSY_TIMEOUT_MS       500U
#define SDMMC_LL_DATA_TIMEOUT_MS 500U

/* Флаги событий передачи данных (соответствуют битам SDMMC_STA, все < бита 31 — совместимы с RTX5) */
#define SDMMC_LL_EVT_DATAEND     SDMMC_STA_DATAEND
#define SDMMC_LL_EVT_DCRCFAIL    SDMMC_STA_DCRCFAIL
#define SDMMC_LL_EVT_DTIMEOUT    SDMMC_STA_DTIMEOUT
#define SDMMC_LL_EVT_TXUNDERR    SDMMC_STA_TXUNDERR
#define SDMMC_LL_EVT_RXOVERR     SDMMC_STA_RXOVERR
#define SDMMC_LL_EVT_DABORT      SDMMC_STA_DABORT
#define SDMMC_LL_EVT_IDMATE      SDMMC_STA_IDMATE

typedef void (*sdmmc_ll_irq_cb_t)(void);
void sdmmc_ll_set_irq_callback(sdmmc_ll_irq_cb_t cb);


/* ============================================================================
 * ТИПЫ ДАННЫХ
 * ==========================================================================*/
typedef enum {
    SDMMC_LL_OK = 0,
    SDMMC_LL_ERR_TIMEOUT,      /* CTIMEOUT или софтовый таймаут */
    SDMMC_LL_ERR_CRC,          /* CCRCFAIL */
    SDMMC_LL_ERR_BUSY_TIMEOUT, /* DTIMEOUT во время R1b busy */
    SDMMC_LL_ERR_STATE,        /* CPSM или DPSM не вернулись в Idle */
    SDMMC_LL_ERR_PARAM
} sdmmc_ll_status_t;

typedef enum {
    SDMMC_RESP_NONE = 0,       /* WAITRESP = 00: ответа нет (CMD0) */
    SDMMC_RESP_SHORT_CRC,      /* WAITRESP = 01: 48 бит с CRC (R1, R6, R7) */
    SDMMC_RESP_SHORT_NOCRC,    /* WAITRESP = 10: 48 бит без CRC (R3 / ACMD41, CMD5) */
    SDMMC_RESP_LONG,           /* WAITRESP = 11: 136 бит с CRC (R2 / CID, CSD) */
    SDMMC_RESP_R1B             /* WAITRESP = 01 + ожидание снятия Busy на SDMMC_D0 */
} sdmmc_resp_type_t;

/* ============================================================================
 * API НИЖНЕГО УРОВНЯ (задел под ARM_DRIVER_MCI)
 * ==========================================================================*/
void              sdmmc_ll_init(void);
void              sdmmc_ll_deinit(void);
uint32_t          sdmmc_ll_set_bus_clock(uint32_t target_hz);
sdmmc_ll_status_t sdmmc_ll_set_bus_width(uint8_t width_bits); /* 1 или 4 */
uint32_t          sdmmc_ll_get_actual_clk_hz(void);
void              sdmmc_ll_set_data_timer_ms(uint32_t timeout_ms);

sdmmc_ll_status_t sdmmc_ll_send_cmd(uint8_t cmd_idx,
                                    uint32_t arg,
                                    sdmmc_resp_type_t resp_type,
                                    bool cmdtrans,
                                    bool cmdstop,
                                    uint32_t *resp_buf,
                                    uint32_t timeout_ms);




/* Подготовка тракта данных и IDMA (вызывать ДО sdmmc_ll_send_cmd с cmdtrans=true) */
sdmmc_ll_status_t sdmmc_ll_setup_transfer(void *buf,
                                          uint32_t block_count,
                                          uint32_t block_size,
                                          bool is_read,
                                          bool is_open_ended,
                                          uint32_t timeout_ms);

/* Ожидание завершения передачи на osEventFlags (RTX5) */
sdmmc_ll_status_t sdmmc_ll_wait_transfer(uint32_t timeout_ms, uint32_t *out_flags);

/* Аварийный или штатный останов DPSM/IDMA */
sdmmc_ll_status_t sdmmc_ll_abort_transfer(void);

uint8_t *sdmmc_ll_get_dma_nc_buf(void);

bool     sdmmc_ll_is_nc_dma_addr(const void *ptr);


#ifdef __cplusplus
}
#endif

#endif /* SDMMC_LL_H */