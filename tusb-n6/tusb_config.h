/*
 * TinyUSB configuration for the QEMU "stm32n6570-dk" CDC echo demo.
 * Based on tinyusb examples/device/cdc_msc_freertos/src/tusb_config.h with
 * MSC removed and the speed pinned to full speed (the QEMU DWC2 gadget is
 * modelled as an FS-only PHY).
 */

#ifndef TUSB_CONFIG_H_
#define TUSB_CONFIG_H_

#ifdef __cplusplus
extern "C" {
#endif

//--------------------------------------------------------------------+
// Board Specific Configuration
//--------------------------------------------------------------------+

// RHPort number used for device (USB1_OTG_HS), defined by the Makefile.
#ifndef BOARD_TUD_RHPORT
  #define BOARD_TUD_RHPORT      0
#endif

#ifndef BOARD_TUD_MAX_SPEED
  #define BOARD_TUD_MAX_SPEED   OPT_MODE_FULL_SPEED
#endif

//--------------------------------------------------------------------+
// COMMON Configuration
//--------------------------------------------------------------------+

// CFG_TUSB_MCU is supplied by the Makefile (OPT_MCU_STM32N6).
#ifndef CFG_TUSB_MCU
  #error CFG_TUSB_MCU must be defined
#endif

#define CFG_TUSB_OS             OPT_OS_FREERTOS

// Debug level; raise with `make TUSB_DEBUG=1` (printf is retargeted to
// USART1 by board_n6.c).
#ifndef CFG_TUSB_DEBUG
  #define CFG_TUSB_DEBUG        0
#endif

//--------------------------------------------------------------------+
// DEVICE Configuration
//--------------------------------------------------------------------+

#define CFG_TUD_ENABLED         1
#define CFG_TUD_MAX_SPEED       BOARD_TUD_MAX_SPEED

#ifndef CFG_TUD_ENDPOINT0_SIZE
  #define CFG_TUD_ENDPOINT0_SIZE  64
#endif

// Class: CDC only
#define CFG_TUD_CDC             1
#define CFG_TUD_CDC_EP_BUFSIZE  64
#define CFG_TUD_CDC_RX_BUFSIZE  64
#define CFG_TUD_CDC_TX_BUFSIZE  64
#define CFG_TUD_CDC_NOTIFY      1

// No host stack on this machine.
#define CFG_TUH_ENABLED         0

#ifdef __cplusplus
}
#endif

#endif /* TUSB_CONFIG_H_ */
