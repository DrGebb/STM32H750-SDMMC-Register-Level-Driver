/**
 * @file
 * @brief   Low-level SDMMC1 hardware driver for STM32H7 using LL and CMSIS-RTOS2.
 */

#include "sdmmc_ll.h"

/** @brief Bitmask to clear all static flags in SDMMC_ICR. */
#define SDMMC_ICR_ALL_STATIC_FLAGS   (SDMMC_ICR_CCRCFAILC   | SDMMC_ICR_DCRCFAILC  | \
                                      SDMMC_ICR_CTIMEOUTC   | SDMMC_ICR_DTIMEOUTC  | \
                                      SDMMC_ICR_TXUNDERRC   | SDMMC_ICR_RXOVERRC   | \
                                      SDMMC_ICR_CMDRENDC    | SDMMC_ICR_CMDSENTC   | \
                                      SDMMC_ICR_DATAENDC    | SDMMC_ICR_DHOLDC     | \
                                      SDMMC_ICR_DBCKENDC    | SDMMC_ICR_DABORTC    | \
                                      SDMMC_ICR_BUSYD0ENDC  | SDMMC_ICR_SDIOITC    | \
                                      SDMMC_ICR_ACKFAILC    | SDMMC_ICR_ACKTIMEOUTC| \
                                      SDMMC_ICR_VSWENDC     | SDMMC_ICR_CKSTOPC    | \
                                      SDMMC_ICR_IDMATEC     | SDMMC_ICR_IDMABTCC)

/** @brief Bitmask to clear command path flags in SDMMC_ICR. */
#define SDMMC_ICR_CMD_FLAGS          (SDMMC_ICR_CCRCFAILC | SDMMC_ICR_CTIMEOUTC | \
                                      SDMMC_ICR_CMDRENDC  | SDMMC_ICR_CMDSENTC  | \
                                      SDMMC_ICR_BUSYD0ENDC| SDMMC_ICR_DTIMEOUTC)

/** @brief Bitmask of data transfer interrupts. */
#define SDMMC_DATA_IRQ_MASK  (SDMMC_MASK_DATAENDIE  | SDMMC_MASK_DCRCFAILIE | \
                              SDMMC_MASK_DTIMEOUTIE | SDMMC_MASK_TXUNDERRIE | \
                              SDMMC_MASK_RXOVERRIE  | SDMMC_MASK_DABORTIE)

/** @brief CMSIS-RTOS2 event flags handle for data transfer completion. */
static osEventFlagsId_t s_evt_flags = NULL;

/** @brief Non-cacheable bounce buffer for SDMMC IDMA transfers. */
static uint8_t s_dma_nc_buf[SDMMC_LL_NC_DMA_BUF_SIZE]
    __attribute__((section(".bss.dma_nc"), aligned(32)));    
    

/** @brief Actual configured SDMMC_CK frequency in Hz. */
static uint32_t s_actual_clk_hz = SDMMC_LL_INIT_CLK_HZ;

/**
 * @brief   Returns a pointer to the internal non-cacheable IDMA bounce buffer.
 * @return  Pointer to the 32-byte aligned non-cacheable DMA buffer.
 */
uint8_t *sdmmc_ll_get_dma_nc_buf(void)
{
    return s_dma_nc_buf;
}

/** @brief Optional external IRQ callback (used by CMSIS-Driver MCI). */
static sdmmc_ll_irq_cb_t s_irq_cb = NULL;

/**
 * @brief   Registers or clears an external SDMMC1 interrupt callback.
 * @param   cb Callback function pointer, or NULL to use internal event flags handling.
 */
void sdmmc_ll_set_irq_callback(sdmmc_ll_irq_cb_t cb)
{
    s_irq_cb = cb;
}

/**
 * @brief   Checks whether a pointer is 4-byte aligned and resides in the non-cacheable DMA region.
 * @param   ptr Pointer to check.
 * @return  true if valid for zero-copy non-cacheable IDMA, false otherwise.
 */
bool sdmmc_ll_is_nc_dma_addr(const void *ptr)
{
    uint32_t addr = (uint32_t)ptr;
    return (((addr & 0x03UL) == 0U) &&
            (addr >= SDMMC_LL_NC_REGION_BASE) &&
            (addr < (SDMMC_LL_NC_REGION_BASE + SDMMC_LL_NC_REGION_SIZE)));
}

/**
 * @brief   Guaranteed delay of >= 7 sdmmc_hclk periods between CLKCR/CMD writes.
 */
static inline void sdmmc_wait_7_hclk(void)
{
    __DSB();
    for (volatile uint32_t i = 0; i < 24U; i++) {
        __NOP();
    }
}

/**
 * @brief   Configures GPIO pins for SDMMC1 (CK, D0..D3, CMD).
 */
static void sdmmc_gpio_init(void)
{
    LL_GPIO_InitTypeDef gpio = {0};

    LL_AHB4_GRP1_EnableClock(LL_AHB4_GRP1_PERIPH_GPIOC);
    LL_AHB4_GRP1_EnableClock(LL_AHB4_GRP1_PERIPH_GPIOD);

    gpio.Mode       = LL_GPIO_MODE_ALTERNATE;
    gpio.Speed      = LL_GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.OutputType = LL_GPIO_OUTPUT_PUSHPULL;
    gpio.Alternate  = SDMMC_LL_GPIO_AF;

    /* SDMMC_CK (PC12) — no pull-up/pull-down */
    gpio.Pin  = SDMMC_LL_CK_PIN;
    gpio.Pull = LL_GPIO_PULL_NO;
    LL_GPIO_Init(SDMMC_LL_CK_PORT, &gpio);

    /* SDMMC_D0..D3 (PC8..PC11) */
    gpio.Pin  = SDMMC_LL_D0_PIN | SDMMC_LL_D1_PIN | SDMMC_LL_D2_PIN | SDMMC_LL_D3_PIN;
    gpio.Pull = (SDMMC_LL_ENABLE_PULLUPS != 0U) ? LL_GPIO_PULL_UP : LL_GPIO_PULL_NO;
    LL_GPIO_Init(SDMMC_LL_D0_PORT, &gpio);

    /* SDMMC_CMD (PD2) */
    gpio.Pin  = SDMMC_LL_CMD_PIN;
    gpio.Pull = (SDMMC_LL_ENABLE_PULLUPS != 0U) ? LL_GPIO_PULL_UP : LL_GPIO_PULL_NO;
    LL_GPIO_Init(SDMMC_LL_CMD_PORT, &gpio);
}

/**
 * @brief   Calculates the SDMMC CLKDIV value for a target bus clock frequency.
 * @param   target_hz Desired SDMMC_CK frequency in Hz.
 * @return  Computed CLKDIV value (0 for bypass, clamped to 0x3FFU max).
 */
static uint32_t sdmmc_calc_clkdiv(uint32_t target_hz)
{
    if ((target_hz == 0U) || (target_hz >= SDMMC_LL_KER_CLK_HZ)) {
        return 0U; /* Bypass: SDMMC_CK = sdmmc_ker_ck / 1 */
    }
    /* Round up so target_hz is not exceeded */
    uint32_t div = (SDMMC_LL_KER_CLK_HZ + (2U * target_hz) - 1U) / (2U * target_hz);
    if (div > 0x3FFU) {
        div = 0x3FFU;
    }
    return div;
}

/**
 * @brief   Waits until both CPSM and DPSM state machines become idle.
 * @param   timeout_ms Maximum wait time in milliseconds.
 * @return  0U if idle, 1U on timeout.
 */
static uint32_t sdmmc_wait_idle_fsm(uint32_t timeout_ms)
{
    uint32_t start = SDMMC_LL_GET_TICK_MS();
    while ((SDMMC_LL_INSTANCE->STA & (SDMMC_STA_CPSMACT | SDMMC_STA_DPSMACT)) != 0U) {
        if ((SDMMC_LL_GET_TICK_MS() - start) > timeout_ms) {
            return 1U;
        }
    }
    return 0U;
}

/**
 * @brief   Initializes SDMMC1 peripheral, GPIO, clocks, NVIC, and RTOS event flags.
 */
void sdmmc_ll_init(void)
{
    /* 1. Enable GPIO clocks and SDMMC1 kernel clock from PLL1Q (100 MHz) */
    sdmmc_gpio_init();
    LL_RCC_SetSDMMCClockSource(SDMMC_LL_RCC_CLKSOURCE);
    LL_AHB3_GRP1_EnableClock(LL_AHB3_GRP1_PERIPH_SDMMC1);

    /* 2. Hardware reset of SDMMC1 (guarantees transition from Power-on to Reset) */
    LL_AHB3_GRP1_ForceReset(LL_AHB3_GRP1_PERIPH_SDMMC1);
    sdmmc_wait_7_hclk();
    LL_AHB3_GRP1_ReleaseReset(LL_AHB3_GRP1_PERIPH_SDMMC1);
    sdmmc_wait_7_hclk();

    /* 3. Power-off (>= 1 ms, lines at '1') per RM0433 Fig. 729 */
    SDMMC_LL_INSTANCE->POWER = 0x00000000UL;
    SDMMC_LL_DELAY_MS(2U);

    /* 4. Configure CLKCR in a single write: <= 400 kHz, 1-bit, SDR */
    uint32_t div = sdmmc_calc_clkdiv(SDMMC_LL_INIT_CLK_HZ);
    s_actual_clk_hz = (div == 0U) ? SDMMC_LL_KER_CLK_HZ : (SDMMC_LL_KER_CLK_HZ / (2U * div));

    uint32_t clkcr = (div << SDMMC_CLKCR_CLKDIV_Pos);
#if (SDMMC_LL_USE_PWRSAV != 0U)
    clkcr |= SDMMC_CLKCR_PWRSAV;
#endif
#if (SDMMC_LL_USE_NEGEDGE != 0U)
    clkcr |= SDMMC_CLKCR_NEGEDGE;
#endif
#if (SDMMC_LL_USE_HWFC != 0U)
    clkcr |= SDMMC_CLKCR_HWFC_EN;
#endif
    /* WIDBUS = 00 (1-bit), DDR = 0, BUSSPEED = 0 (DS/HS), SELCLKRX = 00 (sdmmc_io_in_ck) */
    SDMMC_LL_INSTANCE->CLKCR = clkcr;
    sdmmc_wait_7_hclk();

    /* Reset data and interrupt registers */
    SDMMC_LL_INSTANCE->DCTRL    = 0U;
    SDMMC_LL_INSTANCE->DLEN     = 0U;
    SDMMC_LL_INSTANCE->DTIMER   = 0x00FFFFFFUL;
    SDMMC_LL_INSTANCE->IDMACTRL = 0U;
    SDMMC_LL_INSTANCE->MASK     = 0U;
    SDMMC_LL_INSTANCE->ICR      = SDMMC_ICR_ALL_STATIC_FLAGS;

    /* 5. Power-on (PWRCTRL = 11): enable SDMMC_CK and wait for the first 74 clock cycles */
    SDMMC_LL_INSTANCE->POWER = SDMMC_POWER_PWRCTRL;
    /* At 400 kHz, 74 cycles = 185 us; wait 2 ms for margin */
    SDMMC_LL_DELAY_MS(2U);

    if (s_evt_flags == NULL) {
        s_evt_flags = osEventFlagsNew(NULL);
    } else {
        (void)osEventFlagsClear(s_evt_flags, 0x7FFFFFFFUL);
    }

    NVIC_ClearPendingIRQ(SDMMC_LL_IRQn);
    NVIC_SetPriority(SDMMC_LL_IRQn, 5U);
    NVIC_EnableIRQ(SDMMC_LL_IRQn);
}

/**
 * @brief   De-initializes SDMMC1 peripheral and disables its clock and IRQ.
 */
void sdmmc_ll_deinit(void)
{
    SDMMC_LL_INSTANCE->MASK = 0U;
    LL_AHB3_GRP1_ForceReset(LL_AHB3_GRP1_PERIPH_SDMMC1);
    sdmmc_wait_7_hclk();
    LL_AHB3_GRP1_ReleaseReset(LL_AHB3_GRP1_PERIPH_SDMMC1);
    LL_AHB3_GRP1_DisableClock(LL_AHB3_GRP1_PERIPH_SDMMC1);
    NVIC_DisableIRQ(SDMMC_LL_IRQn);
}

/**
 * @brief   Sets the SDMMC bus clock frequency.
 * @param   target_hz Desired clock frequency in Hz.
 * @return  Actual configured frequency in Hz, or 0U on FSM timeout.
 */
uint32_t sdmmc_ll_set_bus_clock(uint32_t target_hz)
{
    if (sdmmc_wait_idle_fsm(SDMMC_LL_CMD_TIMEOUT_MS) != 0U) {
        return 0U;
    }

    uint32_t div = sdmmc_calc_clkdiv(target_hz);
    s_actual_clk_hz = (div == 0U) ? SDMMC_LL_KER_CLK_HZ : (SDMMC_LL_KER_CLK_HZ / (2U * div));

    uint32_t clkcr = SDMMC_LL_INSTANCE->CLKCR;
    clkcr &= ~SDMMC_CLKCR_CLKDIV_Msk;
    clkcr |= (div << SDMMC_CLKCR_CLKDIV_Pos);

    SDMMC_LL_INSTANCE->CLKCR = clkcr;
    sdmmc_wait_7_hclk();

    return s_actual_clk_hz;
}

/**
 * @brief   Sets the SDMMC data bus width (1-bit or 4-bit).
 * @param   width_bits Bus width in bits (1 or 4).
 * @return  SDMMC_LL_OK on success, or an error status from @ref sdmmc_ll_status_t.
 */
sdmmc_ll_status_t sdmmc_ll_set_bus_width(uint8_t width_bits)
{
    uint32_t widbus_val;
    if (width_bits == 1U) {
        widbus_val = 0U;
    } else if (width_bits == 4U) {
        widbus_val = 1U;
    } else {
        return SDMMC_LL_ERR_PARAM;
    }

    if (sdmmc_wait_idle_fsm(SDMMC_LL_CMD_TIMEOUT_MS) != 0U) {
        return SDMMC_LL_ERR_STATE;
    }

    uint32_t clkcr = SDMMC_LL_INSTANCE->CLKCR;
    clkcr &= ~SDMMC_CLKCR_WIDBUS_Msk;
    clkcr |= (widbus_val << SDMMC_CLKCR_WIDBUS_Pos);

    SDMMC_LL_INSTANCE->CLKCR = clkcr;
    sdmmc_wait_7_hclk();

    return SDMMC_LL_OK;
}

/**
 * @brief   Returns the currently configured SDMMC bus clock frequency.
 * @return  Actual clock frequency in Hz.
 */
uint32_t sdmmc_ll_get_actual_clk_hz(void)
{
    return s_actual_clk_hz;
}

/**
 * @brief   Configures SDMMC_DTIMER based on a timeout in milliseconds.
 * @param   timeout_ms Data timeout duration in milliseconds.
 */
void sdmmc_ll_set_data_timer_ms(uint32_t timeout_ms)
{
    uint64_t ticks = ((uint64_t)s_actual_clk_hz * (uint64_t)timeout_ms) / 1000ULL;
    if (ticks < 100ULL) {
        ticks = 100ULL;
    }
    if (ticks > 0xFFFFFFFFULL) {
        ticks = 0xFFFFFFFFULL;
    }
    SDMMC_LL_INSTANCE->DTIMER = (uint32_t)ticks;
}

/**
 * @brief   Sends an SD/MMC command synchronously and optionally reads its response and waits for R1b busy.
 * @param   cmd_idx    Command index (0..63).
 * @param   arg        32-bit command argument.
 * @param   resp_type  Expected response type.
 * @param   cmdtrans   If true, sets CMDTRANS bit to start data transfer with the command.
 * @param   cmdstop    If true, sets CMDSTOP bit (for CMD12 abort/stop).
 * @param   resp_buf   Optional pointer to buffer for storing response words.
 * @param   timeout_ms Timeout in milliseconds.
 * @return  SDMMC_LL_OK on success, or an error status from @ref sdmmc_ll_status_t.
 */
sdmmc_ll_status_t sdmmc_ll_send_cmd(uint8_t cmd_idx,
                                    uint32_t arg,
                                    sdmmc_resp_type_t resp_type,
                                    bool cmdtrans,
                                    bool cmdstop,
                                    uint32_t *resp_buf,
                                    uint32_t timeout_ms)
{
    /* Wait for the previous command to finish */
    uint32_t start = SDMMC_LL_GET_TICK_MS();
    while ((SDMMC_LL_INSTANCE->STA & SDMMC_STA_CPSMACT) != 0U) {
        if ((SDMMC_LL_GET_TICK_MS() - start) > timeout_ms) {
            return SDMMC_LL_ERR_STATE;
        }
    }

    /* Clear command path flags */
    SDMMC_LL_INSTANCE->ICR = SDMMC_ICR_CMD_FLAGS;

    /* For R1b, a non-zero DTIMER must be set before sending the command */
    if (resp_type == SDMMC_RESP_R1B) {
        if ((SDMMC_LL_INSTANCE->STA & SDMMC_STA_DPSMACT) == 0U) {
            sdmmc_ll_set_data_timer_ms((timeout_ms > 0U) ? timeout_ms : SDMMC_LL_BUSY_TIMEOUT_MS);
        }
    }

    uint32_t waitresp_bits = 0U;
    switch (resp_type) {
        case SDMMC_RESP_NONE:        waitresp_bits = 0U; break; /* 00 */
        case SDMMC_RESP_SHORT_CRC:   waitresp_bits = 1U; break; /* 01 */
        case SDMMC_RESP_R1B:         waitresp_bits = 1U; break; /* 01 */
        case SDMMC_RESP_SHORT_NOCRC: waitresp_bits = 2U; break; /* 10 */
        case SDMMC_RESP_LONG:        waitresp_bits = 3U; break; /* 11 */
        default: return SDMMC_LL_ERR_PARAM;
    }

    uint32_t cmd_reg = ((uint32_t)cmd_idx & SDMMC_CMD_CMDINDEX_Msk) |
                       (waitresp_bits << SDMMC_CMD_WAITRESP_Pos) |
                       SDMMC_CMD_CPSMEN;
    if (cmdtrans) {
        cmd_reg |= SDMMC_CMD_CMDTRANS;
    }
    if (cmdstop) {
        cmd_reg |= SDMMC_CMD_CMDSTOP;
    }

    /* Write ARG first, then CMD + delay >= 7 hclk */
    SDMMC_LL_INSTANCE->ARG = arg;
    SDMMC_LL_INSTANCE->CMD = cmd_reg;
    sdmmc_wait_7_hclk();

    /* Wait for command completion */
    uint32_t done_mask = (resp_type == SDMMC_RESP_NONE)
                         ? SDMMC_STA_CMDSENT
                         : (SDMMC_STA_CMDREND | SDMMC_STA_CCRCFAIL | SDMMC_STA_CTIMEOUT);

    start = SDMMC_LL_GET_TICK_MS();
    uint32_t sta;
    do {
        sta = SDMMC_LL_INSTANCE->STA;
        if ((SDMMC_LL_GET_TICK_MS() - start) > timeout_ms) {
            return SDMMC_LL_ERR_TIMEOUT;
        }
    } while ((sta & done_mask) == 0U);

    /* Read response (useful for debugging even on CRC error) */
    if (resp_buf != NULL) {
        if (resp_type == SDMMC_RESP_LONG) {
            resp_buf[0] = SDMMC_LL_INSTANCE->RESP1;
            resp_buf[1] = SDMMC_LL_INSTANCE->RESP2;
            resp_buf[2] = SDMMC_LL_INSTANCE->RESP3;
            resp_buf[3] = SDMMC_LL_INSTANCE->RESP4;
        } else if (resp_type != SDMMC_RESP_NONE) {
            resp_buf[0] = SDMMC_LL_INSTANCE->RESP1;
        }
    }

    /* Check for command errors */
    if ((sta & SDMMC_STA_CTIMEOUT) != 0U) {
        SDMMC_LL_INSTANCE->ICR = SDMMC_ICR_CTIMEOUTC;
        return SDMMC_LL_ERR_TIMEOUT;
    }
    if ((sta & SDMMC_STA_CCRCFAIL) != 0U) {
        SDMMC_LL_INSTANCE->ICR = SDMMC_ICR_CCRCFAILC;
        if (resp_type != SDMMC_RESP_SHORT_NOCRC) {
            return SDMMC_LL_ERR_CRC;
        }
    }

    /* For R1b response, check Busy on the SDMMC_D0 line (RM0433 Section 55.6.6) */
    if (resp_type == SDMMC_RESP_R1B) {
        if ((SDMMC_LL_INSTANCE->STA & SDMMC_STA_BUSYD0) != 0U) {
            start = SDMMC_LL_GET_TICK_MS();
            while (1) {
                sta = SDMMC_LL_INSTANCE->STA;
                if ((sta & SDMMC_STA_BUSYD0END) != 0U) {
                    SDMMC_LL_INSTANCE->ICR = SDMMC_ICR_BUSYD0ENDC;
                    break;
                }
                if ((sta & SDMMC_STA_DTIMEOUT) != 0U) {
                    SDMMC_LL_INSTANCE->ICR = SDMMC_ICR_DTIMEOUTC;
                    return SDMMC_LL_ERR_BUSY_TIMEOUT;
                }
                if ((SDMMC_LL_GET_TICK_MS() - start) > timeout_ms) {
                    return SDMMC_LL_ERR_BUSY_TIMEOUT;
                }
                SDMMC_LL_DELAY_MS(1U); /* Yield to RTX5 scheduler during long Busy */
            }
        }
    }

    SDMMC_LL_INSTANCE->ICR = SDMMC_ICR_CMDRENDC | SDMMC_ICR_CMDSENTC;
    return SDMMC_LL_OK;
}

/**
 * @brief   Computes the base-2 logarithm of a power-of-two value.
 * @param   val Input value (must be a non-zero power of two).
 * @return  log2(val), or 0xFFU if @p val is zero or not a power of two.
 */
static uint32_t sdmmc_log2_pow2(uint32_t val)
{
    uint32_t n = 0U;
    if ((val == 0U) || ((val & (val - 1U)) != 0U)) {
        return 0xFFU; /* Not a power of two */
    }
    while (val > 1U) {
        val >>= 1U;
        n++;
    }
    return n;
}

/**
 * @brief   Configures SDMMC1 IDMA and data path registers for a data transfer.
 * @param   buf           4-byte aligned DMA buffer pointer.
 * @param   block_count   Number of blocks to transfer.
 * @param   block_size    Block size in bytes (power of two, <= 16384).
 * @param   is_read       true for card-to-host read, false for host-to-card write.
 * @param   is_open_ended true for open-ended multi-block transfer ending with CMD12.
 * @param   timeout_ms    Data timeout in milliseconds.
 * @return  SDMMC_LL_OK on success, or an error status from @ref sdmmc_ll_status_t.
 */
sdmmc_ll_status_t sdmmc_ll_setup_transfer(void *buf,
                                          uint32_t block_count,
                                          uint32_t block_size,
                                          bool is_read,
                                          bool is_open_ended,
                                          uint32_t timeout_ms)
{
    if ((buf == NULL) || (((uint32_t)buf & 0x03UL) != 0U) || (block_count == 0U)) {
        return SDMMC_LL_ERR_PARAM;
    }

    uint32_t dblock_n = sdmmc_log2_pow2(block_size);
    if (dblock_n > 14U) {
        return SDMMC_LL_ERR_PARAM;
    }

    if ((SDMMC_LL_INSTANCE->STA & SDMMC_STA_DPSMACT) != 0U) {
        return SDMMC_LL_ERR_STATE;
    }

    uint32_t total_bytes = block_count * block_size;

    /* Clear old data flags and RTX5 event flags */
    SDMMC_LL_INSTANCE->MASK &= ~SDMMC_DATA_IRQ_MASK;
    SDMMC_LL_INSTANCE->ICR   = SDMMC_ICR_DATAENDC  | SDMMC_ICR_DCRCFAILC |
                               SDMMC_ICR_DTIMEOUTC | SDMMC_ICR_TXUNDERRC |
                               SDMMC_ICR_RXOVERRC  | SDMMC_ICR_DABORTC   |
                               SDMMC_ICR_IDMATEC   | SDMMC_ICR_DBCKENDC;
    if (s_evt_flags != NULL) {
        (void)osEventFlagsClear(s_evt_flags, 0x7FFFFFFFUL);
    }

    /* 1. Configure DTIMER and DLEN first (strictly before DCTRL!) */
    sdmmc_ll_set_data_timer_ms((timeout_ms > 0U) ? timeout_ms : SDMMC_LL_DATA_TIMEOUT_MS);
    SDMMC_LL_INSTANCE->DLEN = total_bytes;

    /* 2. Configure internal IDMA (Single buffer) */
    SDMMC_LL_INSTANCE->IDMABASE0 = (uint32_t)buf;
    SDMMC_LL_INSTANCE->IDMACTRL  = SDMMC_IDMA_IDMAEN;

    /* 3. Enable data interrupts (FIFO interrupts must be disabled when using IDMA!) */
    SDMMC_LL_INSTANCE->MASK |= SDMMC_DATA_IRQ_MASK;

    /* 4. Configure DCTRL (DTEN = 0! DPSM will start on CMD with CMDTRANS = 1) */
    uint32_t dctrl = (dblock_n << SDMMC_DCTRL_DBLOCKSIZE_Pos);
    if (is_read) {
        dctrl |= SDMMC_DCTRL_DTDIR;
    }
    if (is_open_ended) {
        dctrl |= (3UL << SDMMC_DCTRL_DTMODE_Pos); /* DTMODE = 11: ending with CMD12 */
    }
    SDMMC_LL_INSTANCE->DCTRL = dctrl;

    return SDMMC_LL_OK;
}

/**
 * @brief   Waits for the active data transfer to complete via RTOS event flags.
 * @param   timeout_ms Maximum wait time in milliseconds.
 * @param   out_flags  Optional pointer to store captured event or STA flags.
 * @return  SDMMC_LL_OK on success, or an error status from @ref sdmmc_ll_status_t.
 */
sdmmc_ll_status_t sdmmc_ll_wait_transfer(uint32_t timeout_ms, uint32_t *out_flags)
{
    if (s_evt_flags == NULL) {
        return SDMMC_LL_ERR_STATE;
    }

    uint32_t wait_mask = SDMMC_LL_EVT_DATAEND  | SDMMC_LL_EVT_DCRCFAIL |
                         SDMMC_LL_EVT_DTIMEOUT | SDMMC_LL_EVT_TXUNDERR |
                         SDMMC_LL_EVT_RXOVERR  | SDMMC_LL_EVT_DABORT   |
                         SDMMC_LL_EVT_IDMATE;

    uint32_t flags = osEventFlagsWait(s_evt_flags, wait_mask, osFlagsWaitAny, timeout_ms);
    if ((flags & 0x80000000UL) != 0U) {
        /* RTX5 error or event wait timeout */
        SDMMC_LL_INSTANCE->MASK &= ~SDMMC_DATA_IRQ_MASK;
        SDMMC_LL_INSTANCE->IDMACTRL = 0U;
        if (out_flags != NULL) {
            *out_flags = SDMMC_LL_INSTANCE->STA;
        }
        return SDMMC_LL_ERR_TIMEOUT;
    }

    if (out_flags != NULL) {
        *out_flags = flags;
    }

    /* Disable IDMA after transaction completion */
    SDMMC_LL_INSTANCE->IDMACTRL = 0U;
    SDMMC_LL_INSTANCE->DCTRL    = 0U;

    if ((flags & (SDMMC_LL_EVT_DCRCFAIL | SDMMC_LL_EVT_TXUNDERR |
                  SDMMC_LL_EVT_RXOVERR  | SDMMC_LL_EVT_IDMATE)) != 0U) {
        return SDMMC_LL_ERR_CRC;
    }
    if ((flags & SDMMC_LL_EVT_DTIMEOUT) != 0U) {
        return SDMMC_LL_ERR_TIMEOUT;
    }
    if ((flags & SDMMC_LL_EVT_DATAEND) != 0U) {
        return SDMMC_LL_OK;
    }

    return SDMMC_LL_ERR_STATE;
}

/**
 * @brief   Aborts an ongoing data transfer by sending CMD12 with CMDSTOP=1 and resetting IDMA/DCTRL.
 * @return  Execution status from @ref sdmmc_ll_send_cmd.
 */
sdmmc_ll_status_t sdmmc_ll_abort_transfer(void)
{
    uint32_t resp = 0U;
    SDMMC_LL_INSTANCE->MASK &= ~SDMMC_DATA_IRQ_MASK;

    /* Send CMD12 with CMDSTOP = 1 (generates CPSM Abort to DPSM) */
    sdmmc_ll_status_t st = sdmmc_ll_send_cmd(12U, 0U, SDMMC_RESP_R1B,
                                             false, true, &resp, SDMMC_LL_BUSY_TIMEOUT_MS);

    SDMMC_LL_INSTANCE->IDMACTRL = 0U;
    SDMMC_LL_INSTANCE->DCTRL    = 0U;
    SDMMC_LL_INSTANCE->ICR      = SDMMC_ICR_DABORTC | SDMMC_ICR_DATAENDC |
                                  SDMMC_ICR_DCRCFAILC | SDMMC_ICR_DTIMEOUTC |
                                  SDMMC_ICR_TXUNDERRC | SDMMC_ICR_RXOVERRC |
                                  SDMMC_ICR_IDMATEC;
    return st;
}

/**
 * @brief   SDMMC1 NVIC interrupt handler. Delegates to the registered callback or signals RTOS event flags.
 */
void SDMMC1_IRQHandler(void)
{
    uint32_t sta    = SDMMC_LL_INSTANCE->STA;
    uint32_t mask   = SDMMC_LL_INSTANCE->MASK;
    uint32_t active = sta & mask;

    if (s_irq_cb != NULL) {
        s_irq_cb();
        return;
    }

    if ((active & SDMMC_DATA_IRQ_MASK) != 0U) {
        uint32_t evt = active & SDMMC_DATA_IRQ_MASK;
        if ((sta & SDMMC_STA_IDMATE) != 0U) {
            evt |= SDMMC_STA_IDMATE;
            SDMMC_LL_INSTANCE->ICR = SDMMC_ICR_IDMATEC;
        }
        SDMMC_LL_INSTANCE->ICR   = active & SDMMC_DATA_IRQ_MASK;
        SDMMC_LL_INSTANCE->MASK &= ~SDMMC_DATA_IRQ_MASK;
        if (s_evt_flags != NULL) {
            (void)osEventFlagsSet(s_evt_flags, evt);
        }
    }
}