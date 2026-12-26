# STM32H750 SDMMC1 Register-Level Driver & CMSIS-Driver MCI

A lightweight, bare-metal register-level **SDMMC1** driver for **STM32H750VBT6**, wrapped into a standard **`ARM_DRIVER_MCI` (`Driver_MCI0`)** interface for **Keil MDK-Middleware File System** and **Keil RTX5**.

The SDMMC protocol engine, state machines (CPSM/DPSM), and built-in **IDMA** are implemented directly via CMSIS registers (`stm32h7xx.h`), while ST LL (`stm32h7xx_ll_*.h`) is used only for RCC, GPIO, and MPU setup—completely eliminating `STM32 HAL_SD` overhead.

---

## Features & Advantages Over STM32 HAL (`HAL_SD`)

* **Minimal Footprint (~2.54 KB Flash):** Entire SDMMC low-level driver + CMSIS-Driver MCI adapter takes only **2,600 bytes** in Flash (~6.7% of total firmware ROM), compared to tens of kilobytes for `HAL_SD` + Keil's default HAL-backed MCI wrapper.
* **Pure Register-Level SDMMC1 Control:**
  * Direct management of `POWER`, `CLKCR`, `ARG`, `CMD`, `DTIMER`, `DLEN`, `DCTRL`, `IDMACTRL`, `IDMABASE0`, `STA`, `ICR`, and `MASK`.
  * Enforces RM0433 **≥ 7 `sdmmc_hclk` cycles** write-to-write delay on `CLKCR` and `CMD` registers.
  * Hardware Flow Control (`HWFC_EN`) and falling-edge clock dephasing (`NEGEDGE`) enabled for clean 25 MHz / 50 MHz signaling.
  * Full asynchronous `R1b` busy handling via `BUSYD0` / `BUSYD0END` interrupts.
* **Built-in IDMA + D-Cache / MPU Safety:**
  * Uses SDMMC1's internal AHB Master **IDMA** (no external DMA/MDMA channels consumed).
  * Avoids the STM32H7 `DTCM` (`0x20000000`) DMA trap by placing File System buffers (`mc0_cache`) and the `16 KB` bounce buffer (`s_dma_nc_buf`) in a dedicated **32 KB Non-Cacheable AXI SRAM** region (`0x24078000`, MPU Region 1).
  * Automatically handles zero-copy for non-cacheable pointers, bounce buffering for unaligned/DTCM buffers (`≤ 16 KB`), and `SCB_Clean/InvalidateDCache_by_Addr` for large 32-byte-aligned AXI SRAM transfers.
* **RTOS-Native Async Architecture:** Integrates with **Keil RTX5** (`osEventFlags` for standalone tests, non-blocking ISR `ARM_MCI_SignalEvent` callbacks for MDK-Middleware).
* **SDSC & SDHC/SDXC Support:** Verified on a 256 MB `SDSC v2.0` card (byte-addressed, `CCS = 0`, 4-bit @ 25 MHz) as well as standard block-addressed cards.

---

## Firmware Footprint (Post-Link Summary)

Actual linked sizes from the `.map` file (`Total ROM Size = 38,760 B`):

| File | Code (inc. data) | RO Data | RW Data | Flash Footprint |
| :--- | :---: | :---: | :---: | :---: |
| `sdmmc_ll.c` | 1132 *(104 data)* | 0 | 4 | **1136 B** |
| `mci_stm32h750.c` | 1412 *(94 data)* | 52 | 0 | **1464 B** |
| **Total** | **2544** | **52** | **4** | **2600 B (~2.54 KB)** |

> **~6.7%** of the total firmware image (`38,760 B`).

---

## Toolchain & Environment

* **Environment:** VS Code (Keil MDK v6)
* **Toolchain:** Arm Compiler for Embedded 6.24 (`armclang` / `armlink`)
* **Build System:** CMSIS-Toolbox (`csolution` / `cbuild`)
* **Target MCU:** `STM32H750VBT6` (LQFP100, Arm Cortex-M7 with I-Cache & D-Cache enabled, 128 KB Internal Flash, 512 KB AXI SRAM `0x24000000`)
  * **Clock Tree:** `PLL1Q = 100 MHz` (`sdmmc_ker_ck` → `400 kHz` init / `25 MHz` Default Speed / `50 MHz` High Speed), `HCLK = 150 MHz` (`sdmmc_hclk`)
  * **RAM Partitioning (`REGIONS_STM32H750VBTX_H` + `.sct`):**
    * `RW_RAM0`: `0x24000000`, size `0x00078000` (480 KB, cacheable AXI SRAM)
    * `RW_DMA_NC`: `0x24078000`, size `0x00008000` (32 KB, MPU Region 1 `Normal Non-Cacheable`, `.bss.dma_nc`)
* **Storage Media Tested:** `MicroDrive` 256 MB microSD (`SDSC v2.0`, `CCS = 0`, 491,520 sectors × 512 B, 3.3 V, 4-bit bus @ 25 MHz)
* **Drivers & Runtime:**
  * **Low-Level SDMMC:** Pure CMSIS Register-Level `SDMMC1` + `IDMA` driver (`sdmmc_ll.h/.c`), ST LL (`stm32h7xx_ll_*.h`) for RCC/GPIO/MPU
  * **Middleware Adapter:** Custom `ARM_DRIVER_MCI` (`Driver_MCI0`, `mci_stm32h750.c`)
  * **RTOS & Middleware:** `Keil RTX5` (CMSIS-RTOS2), `CMSIS-Compiler` (STDIO retargeted to MDK-MW File System with `__use_no_semihosting`), `Keil::MDK-Middleware@8.3.0` (`File System&MDK:CORE@8.0.3`, Memory Card Drive `M0:`)
* **CMSIS Packs:** `ARM::CMSIS`, `ARM::CMSIS-RTX`, `ARM::CMSIS-Compiler`, `Keil::STM32H7xx_DFP@4.1.3`, `Keil::MDK-Middleware@8.3.0`
* **Debugger / Probe:** VS Code GDB + ST-Link over SWD

---

## Hardware Pinout (`SDMMC1`)

Direct 3.3 V connection (no external 1.8 V voltage-switch transceiver; UHS-I 1.8 V modes disabled):

| Pin | Function | Alternate Function | Pull | Notes |
| :--- | :--- | :---: | :---: | :--- |
| `PC8` | `SDMMC1_D0` | `AF12` | Pull-Up | Data line 0 / Busy signaling |
| `PC9` | `SDMMC1_D1` | `AF12` | Pull-Up | Data line 1 |
| `PC10` | `SDMMC1_D2` | `AF12` | Pull-Up | Data line 2 |
| `PC11` | `SDMMC1_D3` | `AF12` | Pull-Up | Data line 3 |
| `PC12` | `SDMMC1_CK` | `AF12` | No Pull | SD bus clock (`400 kHz` init / `25 MHz` DS) |
| `PD2` | `SDMMC1_CMD` | `AF12` | Pull-Up | Bidirectional command/response line |
| `PD4` | `MicroSD_SW` | GPIO Input | Pull-Up | Optional Card Detect via `SB2` (`MCI_USE_CD_PIN`) |

---

## Memory & MPU Configuration

1. **MPU Region 1 (`MPU_Config` before `SCB_EnableDCache`):**
   * Base Address: `0x24078000`
   * Size: `32 KB`
   * Attributes: `TEX = Level 1`, `Cacheable = Disable`, `Bufferable = Disable`, `Shareable = Disable`, `Full Access`, `XN = Disable Instruction Access` → **Normal Non-Cacheable**.
2. **Linker (`REGIONS_STM32H750VBTX_H` & `.sct`):**
   * `__RAM0_SIZE` reduced from `0x00080000` to `0x00078000` (`480 KB`) so stack/heap/globals never overlap the DMA region.
   * `RW_DMA_NC` (`0x24078000`, `32 KB`) holds `*(.bss.dma_nc)` containing `s_dma_nc_buf` (`16 KB`) and File System `mc0_cache` (`MC0_CACHE_RELOC = 1`, `MC0_CACHE_SECTION = ".bss.dma_nc"`, `9 KB`).

---

## HardFault & Debugging Notes (Root Causes & Fixes)

### 1. `HardFault` (`IMPRECISERR` BusFault, `CFSR = 0x0400`) inside `SCB_CleanInvalidateDCache_by_Addr`
* **Symptom:** Intermittent `HardFault (FORCED)` with `BusFault IMPRECISERR` (`BFARVALID = 0`) triggered during `fmount("M0:")` or `fgets()`/`fclose()`. Exception stack capture (`HardFault_Capture`) pinpointed the crash inside `SCB_CleanInvalidateDCache_by_Addr()` (`armv7m_cachel1.h` writing to `SCB->DCCIMVAC` @ `0xE000EF70`), called from `MCI_SetupTransfer()` on `mc0_cache` (`0x24000460`).
* **Root Cause:**
  1. `mc0_cache` was initially located in cacheable `AXI SRAM` (`0x240000E0`), forcing `MCI_SetupTransfer()` to run `SCB_CleanInvalidateDCache_by_Addr()` on every sector read.
  2. At the time of those runs, **D-Cache had not been initialized/enabled** (`SCB_EnableDCache()` was off), meaning Cortex-M7 D-Cache tag RAM still contained uninitialized reset state when `SCB->DCCIMVAC` was executed.
* **Fix:**
  1. Relocated `mc0_cache` (`MC0_CACHE_RELOC = 1`, `MC0_CACHE_SECTION = ".bss.dma_nc"`) and placed the `16 KB` bounce buffer in `RW_DMA_NC` (`0x24078000`), completely bypassing D-Cache maintenance for normal File System transfers.
  2. Enabled `SCB_EnableICache()` and `SCB_EnableDCache()` immediately after `MPU_Config()` (properly invalidating cache RAM at boot). Both I-Cache and D-Cache are now enabled and verified working.

### 2. Other Key Issues Resolved
* **Pre-`main` `SIGTRAP` in `_ttywrch()` (`BKPT 0xAB`):** `CMSIS-Compiler:CORE` overrides `_sys_open()` but returns `-1` for `":tt"` if `STDIN`/`STDOUT`/`STDERR` are not enabled, causing `armlib` `_initio()` to call semihosting `_ttywrch()`. Fixed by enabling `STDIN`/`STDOUT`/`STDERR` (`Custom` variant with `stdout_putchar`/`stderr_putchar`/`stdin_getchar` stubs) and defining `__use_no_semihosting`, `_ttywrch`, and `_sys_exit`.
* **`_init_alloc` → `_sys_exit(1)` before `main()`:** CubeMX code regeneration reset `Heap_Size` in `startup_stm32h750xx.s` to `0`. Restored `Stack_Size = 0x1000` and `Heap_Size = 0x1000` in startup while keeping `__STACK_SIZE` / `__HEAP_SIZE = 0` in `REGIONS_STM32H750VBTX_H`.
* **`fsNoMedia` on `fmount("M0:")`:** Triggered when `MCI_USE_CD_PIN = 1` if solder bridge `SB2` (`PD4`) is open or has inverted switch polarity. Controlled via `#define MCI_USE_CD_PIN`.
* **SDSC Card Limits & FAT Recovery:** 256 MB SDSC cards require **byte addressing** (`sector * 512`) and max `25 MHz` (`high_speed = 0U`). Mid-write HardFault crashes during early testing left stale FAT/FSInfo data (`"RRaA"` read back instead of file contents), resolved via `fformat("M0:", "")`.

### Prerequisites

The `STM32CubeMX/.../Drivers/` folder is not included in this repository, even though `cproject.yml` references its files. Before building the project, open the `.ioc` file in **STM32CubeMX** and generate the code to populate the required drivers.

## License

Copyright (c) 2026 DrGebb

My original code and documentation in this repository (the SDMMC1 register-level driver, the CMSIS-Driver MCI adapter, the application code and this README) are released under the **MIT License**, see [LICENSE](LICENSE).

### Third-party files

These files remain under the licenses of their owners and are not relicensed under MIT:

- `STM32CubeMX/`: generated by STM32CubeMX, STMicroelectronics, see file headers.
- `RTE/CMSIS/`: Arm, Apache-2.0.
- `RTE/File_System/`: Arm MDK-Middleware configuration files, see file headers.

MDK-Middleware and other CMSIS Packs are not included and are downloaded at build time under their own licenses.

### Toolchain notice

Built with Keil MDK v6 (CMSIS-Toolbox, Arm Compiler for Embedded 6.24) and MDK-Middleware under the MDK-Community (non-commercial) license. Commercial use requires a paid Arm license (MDK Essential / Professional), see [Keil MDK](https://www.keil.arm.com/keil-mdk).
