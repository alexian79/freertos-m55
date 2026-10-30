/*
 * STM32Cube HAL MSP layer for the QEMU "stm32n6570-dk" demo.
 *
 * The Cube HAL calls these from HAL_Init()/HAL_DeInit().  Peripheral-level
 * MSP hooks (UART/DMA/I2C) are not reached: no peripheral is driven through
 * a HAL middleware here, only RCC/PWR register writes from board_n6.c.
 */

#ifdef __GNUC__
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wcast-align"
#endif

#include "stm32n6xx_hal.h"

#ifdef __GNUC__
#pragma GCC diagnostic pop
#endif

void HAL_MspInit(void) {
  /* Nothing to unlock or gate: the QEMU RCC shell accepts every enable
   * write and the PWR block is a stub; the USB power-up sequence in
   * board_n6.c performs the only PWR/RCC writes that matter. */
}

void HAL_MspDeInit(void) {
}
