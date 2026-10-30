/*
 * Mini USB HOST driver for the QEMU "stm32n6570-dk" machine, USB2 OTG_HS.
 *
 * The controller model this driver is written against is
 * ~/qemu/qemu/hw/usb/hcd-dwc2.c (registers in include/hw/usb/dwc2-regs.h);
 * see usb_host.c for the register-level notes and the line references that
 * justify every design decision.  Like the device side, it is a bare register
 * driver - no tinyusb host stack is involved.
 *
 * Everything here is polled: no USB2_OTG_HS_IRQn wiring, and no channel or
 * global interrupt mask is ever programmed, so the model never asserts the
 * controller's IRQ line.
 */

#ifndef USB_HOST_H_
#define USB_HOST_H_

#include <stdint.h>

/* Data-stage direction of a control transfer (matches both
 * bmRequestType bit 7 and HCCHAR.EPDIR). */
#define USBH_DIR_OUT  0u
#define USBH_DIR_IN   1u

/* FreeRTOS task entry: waits HOST_START_DELAY_MS, then powers up USB2,
 * enumerates the device on the root port and runs the CDC-ACM echo
 * round-trip.  Deletes itself when finished.  Created by main(). */
void usb_host_task(void *param);

/* Power/clock bring-up, core reset, host configuration, port reset.
 * Returns 0 on success; failures print a "HOST ... FAIL" line. */
int host_init(void);

/* Blocking control transfer: SETUP stage, optional DATA stage, STATUS stage.
 * `dir` must agree with setup[0] bit 7, `buf`/`len` describe the data stage
 * (len 0 = no data stage).  Returns the number of data-stage bytes moved, or
 * -1 on any error (with s_last_ints-style detail already printed by the
 * caller).  Every stage is bounded by a 100 ms tick-based timeout. */
int ctrl_xfer(const uint8_t setup[8], uint8_t dir, void *buf, uint32_t len);

/* Enumerate whatever is behind the root port and leave s_devaddr on the CDC
 * gadget.  Because the DWC2 model has a single port, the machine inserts a
 * usb-hub in front of the gadget, so this walks two possible topologies:
 *   dwc2 -> gadget:  slice(8) -> SET_ADDRESS(1) -> desc(18) -> config ->
 *                    SET_CONFIGURATION
 *   dwc2 -> hub -> gadget:  the same three steps for the hub (address 1,
 *                    bDeviceClass 0x09, plus GET_HUB_DESCRIPTOR), then
 *                    GET_PORT_STATUS / SET_FEATURE(PORT_POWER|PORT_RESET) on
 *                    the connected port - without that the hub will not
 *                    resolve the gadget's address at all - then the same
 *                    steps again for the gadget at address 2.
 * 0 on success; every failure prints a distinct "HOST ENUM FAIL"/"HOST HUB
 * FAIL" line and returns -1. */
int host_enumerate(void);

/* CDC-ACM class handshake plus one bulk OUT ("PING\n") / bulk IN round-trip.
 * 0 on success. */
int host_cdc_roundtrip(void);

#endif /* USB_HOST_H_ */
