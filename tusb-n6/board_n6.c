/*
 * The MIT License (MIT)
 *
 * Board layer for the QEMU machine "stm32n6570-dk" (STM32N6570-DK as far as
 * the QEMU model goes).  Adapted from tinyusb hw/bsp/stm32n6/family.c and
 * boards/stm32n6570dk/board.h; the differences are listed in board_n6.h and
 * in the project report.
 *
 * This file: board_init() (USB1 power-up + PHY init kept verbatim from
 * family.c), the register-level USART1 console, the FreeRTOS-backed HAL time
 * base and the USB interrupt entry point.
 */

#ifdef __GNUC__
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wcast-align"
#endif

#include "stm32n6xx_hal.h"

#ifdef __GNUC__
#pragma GCC diagnostic pop
#endif

#include "FreeRTOS.h"
#include "task.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include "board_n6.h"
#include "tusb.h"

/*------------------------------------------------------------------+
 | Errors
 *------------------------------------------------------------------+*/

static void Error_Handler(void) {
  console_printf("FATAL: Error_Handler in board_n6.c\r\n");
  taskDISABLE_INTERRUPTS();
  for (;;) {
  }
}

/* Defined here instead of by the vendor system_stm32n6xx.c (not compiled in);
 * only consumed by TinyUSB's GUSBCFG.TRDT lookup and by HAL time-base users. */
uint32_t SystemCoreClock = configCPU_CLOCK_HZ;

void SystemCoreClockUpdate(void) {
  /* QEMU models no clock generation: the RCC shell answers register writes
   * but produces no measurable frequencies.  The core keeps running on the
   * boot configuration, so publish the value FreeRTOS was built with instead
   * of deriving it from the (unmodelled) RCC registers.  The vendor
   * system_stm32n6xx.c is therefore not compiled in. */
  SystemCoreClock = configCPU_CLOCK_HZ;
}

/*------------------------------------------------------------------+
 | Console: USART1 at register level.
 |
 | CMSIS resolves USART1 to USART1_NS (0x42001000) because the build does
 | not use -mcmse; that is exactly the window hw/char/stm32n6_usart.c is
 | mapped at (the machine also aliases it at 0x52001000).  The model keeps
 | ISR.TXE/ISR.TC set always and gates TX accept on CR1.UE, so no baud
 | generator or pin muxing is involved.
 *------------------------------------------------------------------+*/

void console_init(void) {
  USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

static void console_putc(char c) {
  while ((USART1->ISR & USART_ISR_TXE) == 0U) {
  }
  USART1->TDR = (uint32_t) (uint8_t) c;
}

void console_write(const char *str, int len) {
  for (int i = 0; i < len; i++) {
    if (str[i] == '\n') {
      console_putc('\r');
    }
    console_putc(str[i]);
  }
}

void console_printf(const char *fmt, ...) {
  char buf[128];
  va_list ap;
  int n;

  va_start(ap, fmt);
  n = vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);

  if (n < 0) {
    return;
  }
  if (n > (int) sizeof buf - 1) {
    n = (int) sizeof buf - 1;
  }
  console_write(buf, n);
}

/* newlib retarget: lets printf()/TinyUSB log output reach the console.
 * --specs=nosys.specs only pulls in its stub when nothing defines _write. */
int _write(int fd, const char *buf, int len) {
  (void) fd;
  console_write(buf, len);
  return len;
}

int _read(int fd, char *buf, int len) {
  (void) fd;
  int count = 0;
  while (count < len) {
    if ((USART1->ISR & USART_ISR_RXNE) != 0U) {
      buf[count++] = (char) USART1->RDR;
    } else {
      break;
    }
  }
  return count;
}

/* Remaining syscalls newlib's stdio drags in.  Providing them here (instead
 * of linking libnosys' always-failing versions) keeps the link warning-free;
 * behaviour for the unused ones is unchanged. */
int _close(int fd) {
  (void) fd;
  return -1;
}

int _fstat(int fd, struct stat *st) {
  (void) fd;
  st->st_mode = S_IFCHR;
  return 0;
}

off_t _lseek(int fd, off_t offset, int whence) {
  (void) fd; (void) offset; (void) whence;
  return 0;
}

int _isatty(int fd) {
  (void) fd;
  return 1;
}

int _getpid(void) {
  return 1;
}

int _kill(int pid, int sig) {
  (void) pid; (void) sig;
  return -1;
}

/*------------------------------------------------------------------+
 | HAL time base on the FreeRTOS tick.
 |
 | HAL_InitTick() is __weak in the HAL and would arm SysTick, which the
 | FreeRTOS port owns; HAL_GetTick()/HAL_Delay() are __weak too.
 | Before vTaskStartScheduler() the tick counter simply reads 0, so the
 | boot sequence below must not contain any HAL wait expressed in ticks
 | (HAL_RCC_OscConfig's HSERDY poll terminates on the flag itself and is
 | fine; HAL_PWREx_ConfigSupply() waits for PWR->VOSCR.ACTVOSRDY, which the
 | QEMU PWR stub never sets, and is deliberately not called).
 *------------------------------------------------------------------+*/

HAL_StatusTypeDef HAL_InitTick(uint32_t TickPriority) {
  (void) TickPriority;
  return HAL_OK;
}

void HAL_IncTick(void) {
  /* The FreeRTOS SysTick handler owns the tick; nothing to increment here. */
}

uint32_t HAL_GetTick(void) {
  return (uint32_t) xTaskGetTickCount() * (uint32_t) portTICK_PERIOD_MS;
}

void HAL_Delay(uint32_t Delay) {
  vTaskDelay(pdMS_TO_TICKS(Delay));
}

/*------------------------------------------------------------------+
 | Clocks
 *------------------------------------------------------------------+*/

/* Keep the CPU/System clock on the boot source (HSI): switching to PLL1 as
 * board.h does has no observable effect on QEMU and would add HAL clock
 * switching on top.  HSE (the 48 MHz PHY reference on the real DK) is turned
 * on through the RCC model - RCC_SR.HSERDY reads 1 there, so the HAL poll
 * ends on its first iteration - and the USB OTG/PHY muxes are set to it, as
 * far as registers go. */
static void SystemClock_Config(void) {
  RCC_OscInitTypeDef osc = {0};
  RCC_PeriphCLKInitTypeDef periph = {0};

  osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  osc.HSEState = RCC_HSE_ON;
  if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
    Error_Handler();
  }

  /* USB OTG HS1 reference = HSE direct (board.h).  The current HAL renamed
   * RCC_USB*REFCLKSOURCE_HSE_DIRECT to RCC_USB*CLKSOURCE_HSE_DIRECT. */
  periph.PeriphClockSelection = RCC_PERIPHCLK_USBOTGHS1;
  periph.UsbOtgHs1ClockSelection = RCC_USBOTGHS1CLKSOURCE_HSE_DIRECT;
  if (HAL_RCCEx_PeriphCLKConfig(&periph) != HAL_OK) {
    Error_Handler();
  }

  periph.PeriphClockSelection = RCC_PERIPHCLK_USBPHY1;
  periph.UsbPhy1ClockSelection = RCC_USBPHY1CLKSOURCE_HSE_DIRECT;
  if (HAL_RCCEx_PeriphCLKConfig(&periph) != HAL_OK) {
    Error_Handler();
  }
}

/*------------------------------------------------------------------+
 | board_init
 *------------------------------------------------------------------+*/

void board_init(void) {
  /* Enable BusFault and SecureFault handlers (HardFault is default). */
  SCB->SHCSR |= (SCB_SHCSR_BUSFAULTENA_Msk | SCB_SHCSR_SECUREFAULTENA_Msk);

  console_init();

  /* I/D caches stay disabled: the MPU regions that make the TinyUSB buffers
   * non-cacheable on real silicon are not configured here, and QEMU does not
   * model cache effects at all. */

  HAL_PWREx_EnableVddA();
  HAL_PWREx_EnableVddIO2();
  HAL_PWREx_EnableVddIO3();
  HAL_PWREx_EnableVddIO4();
  HAL_PWREx_EnableVddIO5();

  HAL_Init();

  SystemClock_Config();

  /* Enable all GPIO clocks (family.c); no pin is actually used - the console
   * is a register shell and USB needs no GPIO on this model. */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();

  /* FreeRTOS owns SysTick; disable it until the scheduler arms it. */
  SysTick->CTRL &= ~1U;
  /* FreeRTOS requires all priority bits to be pre-emption bits; the reset
   * AIRCR.PRIGROUP (QEMU ships the ARM default group value) fails the
   * portAIRCR_REG assert in port.c, so group everything before the kernel
   * starts touching priorities. */
  NVIC_SetPriorityGrouping(0);

  /* USB IRQ must stay below configMAX_SYSCALL_INTERRUPT_PRIORITY (numerically
   * higher) because the DWC2 ISR calls queue APIs. */
  NVIC_SetPriority(USB1_OTG_HS_IRQn, 6);
  NVIC_EnableIRQ(USB1_OTG_HS_IRQn);

  /* ---- USB1 (DWC2 device, TinyUSB rhport 0) power-up: verbatim family.c ---- */
  __HAL_RCC_USB1_OTG_HS_CLK_ENABLE();
  /* __HAL_RCC_PWR_CLK_ENABLE() is only declared by the HAL when
   * CPU_IN_SECURE_STATE is defined (-mcmse build, secure alias bases).
   * This build uses the non-secure CMSIS view, so call the LL primitive the
   * macro expands to; the register effect is identical. */
  LL_AHB4_GRP1_EnableClock(LL_AHB4_GRP1_PERIPH_PWR);
  HAL_PWREx_EnableVddUSBVMEN();
  /* VDDUSB33 ready wait.  family.c writes this as
   * `while (__HAL_PWR_GET_FLAG(PWR_FLAG_USB33RDY));`, but that macro returns
   * TRUE when VDD33USB *is* ready (PWR->SVMCR3.USB33RDY set), so the ST line
   * spins while the supply is good and falls through when it is not - i.e. it
   * hangs on real silicon only by accident and would hang here exactly when
   * the QEMU PWR model starts reporting USB33RDY=1.  Wait for the flag the
   * other way round, bounded: the QEMU PWR block is an unimplemented device
   * today, so neither polarity may ever be observable, and the boot must not
   * deadlock on it. */
  for (uint32_t guard = 0; guard < 1000000U; guard++) {
    if (__HAL_PWR_GET_FLAG(PWR_FLAG_USB33RDY)) {
      break;
    }
  }
  HAL_PWREx_EnableVddUSB();

  LL_AHB5_GRP1_ForceReset(0x00800000);
  __HAL_RCC_USB1_OTG_HS_FORCE_RESET();
  __HAL_RCC_USB1_OTG_HS_PHY_FORCE_RESET();

  LL_RCC_HSE_SelectHSEDiv2AsDiv2Clock();
  LL_AHB5_GRP1_ReleaseReset(0x00800000);

  /* Peripheral clock enable */
  __HAL_RCC_USB1_OTG_HS_CLK_ENABLE();

  /* Required few clock cycles before accessing USB PHY Controller Registers */
  for (volatile uint32_t i = 0; i < 10; i++) {
    __NOP();
  }

  USB1_HS_PHYC->USBPHYC_CR &= ~(0x7 << 0x4);

  USB1_HS_PHYC->USBPHYC_CR |= (0x1 << 16) |
                              (0x2 << 4) |
                              (0x1 << 2) |
                              0x1U;

  __HAL_RCC_USB1_OTG_HS_PHY_RELEASE_RESET();

  /* Required few clock cycles before Releasing Reset */
  for (volatile uint32_t i = 0; i < 10; i++) {
    __NOP();
  }

  __HAL_RCC_USB1_OTG_HS_RELEASE_RESET();

  /* Peripheral PHY clock enable */
  __HAL_RCC_USB1_OTG_HS_PHY_CLK_ENABLE();
  /* ---------------------------------------------------------------------- */

  console_printf("\r\ntusb-n6: STM32N6570-DK (QEMU) CDC echo, FreeRTOS + tinyusb\r\n");
}

/*------------------------------------------------------------------+
 | USB2 (DWC2 host, QEMU hw/usb/hcd-dwc2.c) power-up
 |
 | Called from usb_host.c rather than board_init() so the CDC device demo
 | boots exactly as before when the host task is not present.  This is the
 | family.c USB1 recipe above transposed to the USB2 instances: VddUSB and
 | VddUSBVMEN were already enabled there and are shared by both PHYs, so only
 | the OTG2/PHY2/PHYCTL2 resets and clock enables are repeated here.  Under
 | QEMU none of this has an observable effect (RCC is a register shell and the
 | dwc2 model ignores it), but the sequence is kept intact for silicon.
 *------------------------------------------------------------------+*/

/* AHB5 OTG2 PHY controller bit; family.c uses 0x00800000 (OTG1PHYCTL) for the
 * same step on USB1.  No CMSIS define exists for either bit. */
#define AHB5_OTG2_PHYCTL 0x01000000U

void board_usb2_host_power_init(void) {
  __HAL_RCC_USB2_OTG_HS_CLK_ENABLE();
  HAL_PWREx_EnableVddUSBVMEN();
  HAL_PWREx_EnableVddUSB();

  LL_AHB5_GRP1_ForceReset(AHB5_OTG2_PHYCTL);
  __HAL_RCC_USB2_OTG_HS_FORCE_RESET();
  __HAL_RCC_USB2_OTG_HS_PHY_FORCE_RESET();

  /* Idempotent: the same HSE-div2 routing the USB1 PHY needs (shared PHY). */
  LL_RCC_HSE_SelectHSEDiv2AsDiv2Clock();
  LL_AHB5_GRP1_ReleaseReset(AHB5_OTG2_PHYCTL);

  /* Peripheral clock enable */
  __HAL_RCC_USB2_OTG_HS_CLK_ENABLE();

  /* Required few clock cycles before accessing USB PHY Controller Registers */
  for (volatile uint32_t i = 0; i < 10; i++) {
    __NOP();
  }

  USB2_HS_PHYC->USBPHYC_CR &= ~(0x7 << 0x4);

  USB2_HS_PHYC->USBPHYC_CR |= (0x1 << 16) |
                              (0x2 << 4) |
                              (0x1 << 2) |
                              0x1U;

  __HAL_RCC_USB2_OTG_HS_PHY_RELEASE_RESET();

  /* Required few clock cycles before Releasing Reset */
  for (volatile uint32_t i = 0; i < 10; i++) {
    __NOP();
  }

  __HAL_RCC_USB2_OTG_HS_RELEASE_RESET();

  /* Peripheral PHY clock enable */
  __HAL_RCC_USB2_OTG_HS_PHY_CLK_ENABLE();
}

/*------------------------------------------------------------------+
 | Board porting API (no GPIO on the QEMU model)
 *------------------------------------------------------------------+*/

void board_led_write(bool state) {
  (void) state;
}

uint32_t board_button_read(void) {
  return 0;
}

size_t board_usb_get_serial(uint16_t serial_utf16[], size_t max_chars) {
  /* UID_BASE (0x46009014) is not mapped on the QEMU machine, so report a
   * fixed serial instead of tinyusb's board_api UID reader. */
  static const char serial[] = "QEMU-N6-0001";
  size_t n = strlen(serial);

  if (n > max_chars) {
    n = max_chars;
  }
  for (size_t i = 0; i < n; i++) {
    serial_utf16[i] = (uint16_t) serial[i];
  }
  return n;
}

/*------------------------------------------------------------------+
 | Interrupt entry points
 *------------------------------------------------------------------+*/

/* OTG_HS is TinyUSB rhport 0 on the STM32N6 port (family.c). */
void USB1_OTG_HS_IRQHandler(void) {
  tud_int_handler(0);
}

/* Required by __libc_init_array when linking with -nostartfiles. */
void _init(void) {
}
