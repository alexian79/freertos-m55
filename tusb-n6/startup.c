/* Minimal bare-metal startup for Cortex-M55 on QEMU -M stm32n6570-dk.
 *
 * The machine boots the CM55 secure with init-svtor = 0x10000000 (secure ITCM
 * alias), so the vector table is linked there; everything else lives in
 * AXISRAM2 (see tusb-n6.ld).  QEMU loads the ELF by program headers, so .data
 * needs no boot-time copy.
 */

#include <inttypes.h>
#include <stdint.h>

#include "board_n6.h"

extern uint32_t _sbss, _ebss, _estack;

extern void main(void);

/* FreeRTOS handlers, renamed by FreeRTOSConfig.h. */
extern void SVC_Handler(void);
extern void PendSV_Handler(void);
extern void SysTick_Handler(void);

/* USB1 OTG HS (DWC2 device) - TinyUSB rhport 0, IRQ 177. */
extern void USB1_OTG_HS_IRQHandler(void);

__attribute__((used)) void NMI_Handler(void);
__attribute__((used)) void HardFault_Handler(void);
__attribute__((used, naked)) static void Default_Handler(void);

void HardFault_Handler_c(uint32_t *frame) __attribute__((used));

void NMI_Handler(void) {
  console_printf("NMI\r\n");
  for (;;) {
  }
}

void HardFault_Handler_c(uint32_t *frame) {
  volatile uint32_t *hfsr = (volatile uint32_t *) 0xE000ED2CUL;
  volatile uint32_t *cfsr = (volatile uint32_t *) 0xE000ED28UL;
  volatile uint32_t *bfar = (volatile uint32_t *) 0xE000ED38UL;
  volatile uint32_t *mmfar = (volatile uint32_t *) 0xE000ED34UL;
  volatile uint32_t *cpacr = (volatile uint32_t *) 0xE000ED88UL;
  volatile uint32_t *fpccr = (volatile uint32_t *) 0xE000EF34UL;
  uint32_t control;

  __asm volatile("mrs %0, control" : "=r"(control));
  console_printf("HARDFAULT: pc=%08" PRIx32 " lr=%08" PRIx32 " psr=%08" PRIx32
                 " sp=%08" PRIx32 "\r\n",
                 frame[6], frame[5], frame[7], (uint32_t) (uintptr_t) frame);
  console_printf("HFSR=%08" PRIx32 " CFSR=%08" PRIx32
                 " BFAR=%08" PRIx32 " MMFAR=%08" PRIx32 "\r\n",
                 *hfsr, *cfsr, *bfar, *mmfar);
  console_printf("CPACR=%08" PRIx32 " FPCCR=%08" PRIx32
                 " CONTROL=%08" PRIx32 "\r\n",
                 *cpacr, *fpccr, control);

  for (;;) {
  }
}

void HardFault_Handler(void) {
  __asm volatile(
      "tst lr, #4                \n"
      "ite eq                    \n"
      "mrseq r0, msp             \n"
      "mrsne r0, psp             \n"
      "b HardFault_Handler_c     \n"
  );
}

static void Default_Handler(void) {
  for (;;) {
  }
}

void Reset_Handler(void) {
  /* Enable full CP10/CP11 FPU access before any context touches s0-s31. */
  __asm volatile(
      "ldr r0, =0xE000ED88       \n"
      "ldr r1, [r0]              \n"
      "orr r1, r1, #(0xF << 20)  \n"
      "str r1, [r0]              \n"
      "dsb                       \n"
      "isb                       \n"
  );

  for (uint32_t *p = &_sbss; p < &_ebss; p++) {
    *p = 0U;
  }

  main();

  for (;;) {
  }
}

/* STM32N6 has 192 external interrupts (USB1_OTG_HS = 177). */
#define NIRQ 192

__attribute__((used, section(".vectors")))
uint32_t vectors[] = {
  (uint32_t) &_estack,
  (uint32_t) &Reset_Handler,
  (uint32_t) &NMI_Handler,
  (uint32_t) &HardFault_Handler,
  (uint32_t) &Default_Handler,   /* MemManage */
  (uint32_t) &Default_Handler,   /* BusFault */
  (uint32_t) &Default_Handler,   /* UsageFault */
  (uint32_t) &Default_Handler,   /* SecureFault */
  (uint32_t) &Default_Handler,   /* Reserved */
  (uint32_t) &Default_Handler,   /* Reserved */
  (uint32_t) &Default_Handler,   /* Reserved */
  (uint32_t) &SVC_Handler,
  (uint32_t) &Default_Handler,   /* DebugMon */
  (uint32_t) &Default_Handler,   /* Reserved */
  (uint32_t) &PendSV_Handler,
  (uint32_t) &SysTick_Handler,
  /* External IRQ 0 .. NIRQ-1; USB1_OTG_HS (vector 16+177) goes to TinyUSB.
   * Split around it so no initialiser is overridden. */
  [16 ... 16 + 176] = (uint32_t) &Default_Handler,
  [16 + 177] = (uint32_t) &USB1_OTG_HS_IRQHandler,
  [16 + 178 ... 15 + NIRQ] = (uint32_t) &Default_Handler,
};
