/*
 * Board layer for the QEMU "stm32n6570-dk" machine: STM32N6570-DK taken as
 * far as the QEMU model goes (see local://n6-contract4.md).
 *
 * Adapted from tinyusb hw/bsp/stm32n6/family.c + boards/stm32n6570dk/board.h.
 * Removed on purpose: MPU config, RIF/system isolation, ETM trace, TCPP0203
 * USB-PD (I2C), UCPD1 interrupt, HAL_UART-based console, pin table,
 * HAL_PWREx_ConfigSupply() and the HSI/PLL clock switch (see comments).
 */

#ifndef BOARD_N6_H_
#define BOARD_N6_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "stm32n657xx.h"

/* Device tree / console helpers (implemented in board_n6.c). */
void board_init(void);
void board_led_write(bool state);
uint32_t board_button_read(void);

void console_init(void);
void console_write(const char *str, int len);
void console_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/* Reported to TinyUSB for the iSerialNumber string descriptor. */
size_t board_usb_get_serial(uint16_t *serial_utf16, size_t max_len);

/* USB2 OTG_HS (the QEMU dwc2 HOST model) clocks/resets/PHY, run by the host
 * driver before it touches the controller registers. */
void board_usb2_host_power_init(void);

#endif /* BOARD_N6_H_ */
