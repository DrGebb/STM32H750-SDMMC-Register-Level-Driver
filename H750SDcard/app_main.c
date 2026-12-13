/**
 * @file
 * @brief   Application entry point, filesystem test, semihosting stubs, and
 * HardFault handler.
 */

#include "app_main.h"
#include "cmsis_os2.h"
#include "rl_fs.h"
#include "sdmmc_ll.h"
#include <stdio.h>

/** @brief Force the linker to emit an error if any semihosting function
 * remains. */
__asm(".global __use_no_semihosting\n\t");

/**
 * @brief   Stub for semihosting TTY character output.
 * @param   ch Character to output (unused).
 */
void _ttywrch(int ch) { (void)ch; }

/**
 * @brief   Stub for system exit (enters an infinite loop).
 * @param   return_code Exit status code (unused).
 */
void _sys_exit(int return_code) {
  (void)return_code;
  while (1) {
  }
}

/**
 * @brief   Retarget stub for standard output character write.
 * @param   ch Character to write.
 * @return  The character passed in.
 */
int stdout_putchar(int ch) {
  (void)ch;
  return ch;
}

/**
 * @brief   Retarget stub for standard error character write.
 * @param   ch Character to write.
 * @return  The character passed in.
 */
int stderr_putchar(int ch) {
  (void)ch;
  return ch;
}

/**
 * @brief   Retarget stub for standard input character read.
 * @return  Always returns -1 (no input available).
 */
int stdin_getchar(void) { return -1; }

/**
 * @brief   Initializes, mounts (formatting if necessary), and tests the M0:
 * filesystem.
 */
void app_fs_test(void) {
  fsStatus st;

  st = finit("M0:");
  if (st != fsOK) {
    /* Driver initialization error */
    return;
  }

  st = fmount("M0:");

  if (st == fsNoFileSystem) {

    /* Clean format to optimal FAT (FAT16/FAT32) */
    st = fformat("M0:", "");
    if (st != fsOK) {
      return;
    }

    /* Remount after formatting */
    st = fmount("M0:");
    if (st != fsOK) {
      return;
    }
  }

  /* Create and write to file */
  FILE *f = fopen("M0:\\test.txt", "w");
  if (f != NULL) {
    fprintf(f, "STM32H750 SDMMC1 + Keil MDK FS OK!\r\n");
    fclose(f);
  }

  /* Read back */
  char line[64] = {0};
  f = fopen("M0:\\test.txt", "r");
  if (f != NULL) {
    fgets(line, sizeof(line), f);
    fclose(f);
  }
}

/**
 * @brief   Main RTOS application task.
 * @param   arg Thread argument (unused).
 */
void Task_Main(void *arg) {
  (void)arg;

  app_fs_test();

  while (1) {

    osDelay(100);
  }
}

/**
 * @brief   Initializes the CMSIS-RTOS2 kernel, creates the main task, and
 * starts the scheduler.
 */
void app_main(void) {

  osKernelInitialize();

  static const osThreadAttr_t main_task_attr = {.name = "Task_Main",
                                                .stack_size = 4096U};
  (void)osThreadNew(Task_Main, NULL, &main_task_attr);

  osKernelStart();
  for (;;) {
  }
}

/** @brief Captured CPU registers and fault status during a HardFault exception.
 */
volatile uint32_t hf_r0, hf_r1, hf_r2, hf_r3, hf_r12, hf_lr, hf_pc, hf_psr,
    hf_cfsr, hf_sp;

/**
 * @brief   Captures stacked CPU registers and CFSR upon HardFault and triggers
 * a breakpoint.
 * @param   sp Pointer to the active stack frame (MSP or PSP).
 */
__attribute__((used)) void HardFault_Capture(uint32_t *sp) {
  hf_sp = (uint32_t)sp;
  hf_r0 = sp[0];
  hf_r1 = sp[1];
  hf_r2 = sp[2];
  hf_r3 = sp[3];
  hf_r12 = sp[4];
  hf_lr = sp[5];
  hf_pc = sp[6];
  hf_psr = sp[7];
  hf_cfsr = SCB->CFSR;
  __BKPT(0);
  while (1) {
    // __NOP();
  }
}

/**
 * @brief   Naked HardFault exception handler that extracts the active stack
 * pointer and branches to HardFault_Capture.
 */
__attribute__((naked)) void HardFault_Handler(void) {
  __asm volatile("tst lr, #4          \n"
                 "ite eq              \n"
                 "mrseq r0, msp       \n"
                 "mrsne r0, psp       \n"
                 "b HardFault_Capture \n");
}