/*
 * CDC echo application for the QEMU "stm32n6570-dk" machine.
 * Adapted from tinyusb examples/device/cdc_msc_freertos/src/main.c with the
 * MSC side removed (see local://n6-contract4.md).
 */

#include "board_n6.h"
#include "tusb.h"
#include "usb_host.h"
#include "FreeRTOS.h"
#include "task.h"

/* Stacks are in words; tasks that format console output need headroom for
 * newlib's vsnprintf frame (QEMU models PSPLIM and faults on overflow). */
#define USBD_STACK_SIZE     (configMINIMAL_STACK_SIZE * 4)
#define CDC_STACK_SIZE      (configMINIMAL_STACK_SIZE * 4)
#define BLINKY_STACK_SIZE   (configMINIMAL_STACK_SIZE * 2)
/* The host task formats output too and nests deeper (enumerate -> ctrl_xfer
 * -> chan_xfer), so it gets more headroom than the device tasks. */
#define USBH_STACK_SIZE     (configMINIMAL_STACK_SIZE * 6)

static void usb_device_task(void *param);
static void cdc_task(void *param);
static void led_blinking_task(void *param);

int main(void) {
  board_init();

  console_printf("  FreeRTOS heap: %u KB, tick %u Hz\r\n",
                 (unsigned) (configTOTAL_HEAP_SIZE / 1024), (unsigned) configTICK_RATE_HZ);
  xTaskCreate(led_blinking_task, "blinky", BLINKY_STACK_SIZE, NULL, 1, NULL);
  xTaskCreate(usb_device_task, "usbd", USBD_STACK_SIZE, NULL, configMAX_PRIORITIES - 1, NULL);
  xTaskCreate(cdc_task, "cdc", CDC_STACK_SIZE, NULL, configMAX_PRIORITIES - 2, NULL);
#ifndef APP_NO_HOST
  /* USB2 host demo: polls the dwc2 model, so it must never be starved by the
   * device tasks it yields to; priority 2 keeps it above blinky only. */
  xTaskCreate(usb_host_task, "usbhost", USBH_STACK_SIZE, NULL, 2, NULL);
#endif

  vTaskStartScheduler();

  /* Only reached if the scheduler could not start (out of heap). */
  console_printf("FATAL: scheduler did not start\r\n");
  for (;;) {
  }

  return 0;
}

//--------------------------------------------------------------------+
// USB Device Driver task
//--------------------------------------------------------------------+
static void usb_device_task(void *param) {
  (void) param;

  // Init device stack on the configured roothub port (USB1_OTG_HS).  Must run
  // after the scheduler starts: the DWC2 ISR uses TinyUSB's OSAL queues.
  tusb_rhport_init_t dev_init = {
    .role = TUSB_ROLE_DEVICE,
    .speed = TUSB_SPEED_AUTO
  };
  if (!tusb_init(BOARD_TUD_RHPORT, &dev_init)) {
    console_printf("FATAL: tusb_init failed\r\n");
  }
  console_printf("usbd: tinyusb started (rhport %u)\r\n", (unsigned) BOARD_TUD_RHPORT);

  for (;;) {
    // Wait for USB events, then push any echoed bytes out.
    tud_task();
    tud_cdc_write_flush();
  }
}

//--------------------------------------------------------------------+
// USB CDC
//--------------------------------------------------------------------+
static void cdc_task(void *param) {
  (void) param;

  for (;;) {
    while (tud_cdc_available()) {
      uint8_t buf[64];
      uint32_t count = tud_cdc_read(buf, sizeof(buf));

      // Echo back to the host.
      tud_cdc_write(buf, count);
    }

    tud_cdc_write_flush();
    vTaskDelay(1);
  }
}

//--------------------------------------------------------------------+
// Device callbacks
//--------------------------------------------------------------------+
void tud_mount_cb(void) {
  console_printf("usb: mounted, speed=%s\r\n",
                 tud_speed_get() == TUSB_SPEED_FULL ? "FS" :
                 tud_speed_get() == TUSB_SPEED_HIGH ? "HS" : "LS");
}

void tud_umount_cb(void) {
  console_printf("usb: unmounted\r\n");
}

void tud_suspend_cb(bool remote_wakeup_en) {
  (void) remote_wakeup_en;
  console_printf("usb: suspended\r\n");
}

void tud_resume_cb(void) {
  console_printf("usb: resumed\r\n");
}

// Invoked when cdc line state changed e.g. terminal opened/closed (DTR)
void tud_cdc_line_state_cb(uint8_t itf, bool dtr, bool rts) {
  (void) itf;
  console_printf("cdc: line state dtr=%d rts=%d\r\n", (int) dtr, (int) rts);
}

// Invoked when CDC interface received data from host
void tud_cdc_rx_cb(uint8_t itf) {
  (void) itf;
}

//--------------------------------------------------------------------+
// BLINKING TASK (LED is a no-op on this model - keeps the watchdog-free
// idle heartbeat of the reference example)
//--------------------------------------------------------------------+
static void led_blinking_task(void *param) {
  (void) param;
  static bool led_state = false;

  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(1000));
    board_led_write(led_state);
    led_state = !led_state;
  }
}

//--------------------------------------------------------------------+
// FreeRTOS hooks / assertions
//--------------------------------------------------------------------+
void vAssertCalled(const char *file, int line) {
  console_printf("ASSERT %s:%d\r\n", file, line);
  taskDISABLE_INTERRUPTS();
  for (;;) {
  }
}

void vApplicationMallocFailedHook(void) {
  console_printf("MALLOC FAILED\r\n");
  taskDISABLE_INTERRUPTS();
  for (;;) {
  }
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) {
  (void) xTask;
  console_printf("STACK OVERFLOW: %s\r\n", pcTaskName);
  taskDISABLE_INTERRUPTS();
  for (;;) {
  }
}
