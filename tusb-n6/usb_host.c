/*
 * usb_host.c - polled mini USB HOST driver + CDC-ACM enumeration demo for the
 * USB2 OTG_HS controller of the QEMU "stm32n6570-dk" machine.
 *
 * THE SPECIFICATION IS THE QEMU MODEL, NOT THE SYNOPSYS DATABOOK
 * ------------------------------------------------------------
 * Everything below is written against ~/qemu/qemu/hw/usb/hcd-dwc2.c
 * (+ include/hw/usb/dwc2-regs.h), which is what answers the reads and writes
 * this driver issues.  Where the model differs from real silicon the model
 * wins; the interesting divergences are called out inline with line numbers:
 *
 *  1. DMA mode only.  The FIFO window at +0x1000 is a stub that logs
 *     "FIFO read/write not implemented" (1180-1196) and only HPTXFSIZ at 0x100
 *     is decoded in the FIFO-size window (1110-1116, 1147-1152), so slave
 *     (FIFO) mode cannot be driven at all.  Transfers move data through
 *     HCDMA in the controller's own address space (dma_memory_read at 275,
 *     dma_memory_write at 331) built from the "dma-mr" link (1351-1354),
 *     regardless of GAHBCFG.DMA_EN; the bit is still set for silicon parity.
 *     The machine links dma-mr to system memory, and .bss lives in ITCM
 *     (0x1000xxxx), so ordinary aligned static buffers are valid DMA
 *     targets - no MPU/cache care is needed (caches are off in this build).
 *
 *  2. No framing dependency.  Enabling a channel (HCCHAR.CHENA 0->1,
 *     1013-1015) runs the packet synchronously inside the write handler via
 *     dwc2_enable_chan() (1050-1051 -> 611-659); continuation of NAK'd or
 *     async packets is driven by a plain 250 us QEMU bottom half
 *     (work_bh/work_timer, 567-609, 604-607, 1221-1227).  HFIR writes are
 *     accepted and ignored (893-894) and HCFG is stored without being read
 *     (938-939), so HCFG.SCHED/HFIR=6000 do not gate anything - polling is
 *     legal.  The one hard requirement that follows: the poll loop MUST give
 *     the CPU back periodically (vTaskDelay below), because async packet
 *     completion runs in QEMU's main loop, not in the guest's MMIO reads.
 *
 *  3. HCTSIZ.PID lives in bits 30:29 here (TSIZ_SC_MC_PID_MASK in
 *     dwc2-regs.h:806), not 31:30, and the only use made of it is
 *     "control + PID==SETUP => SETUP token, else IN/OUT from HCCHAR.EPDIR"
 *     (238, 259-263, 628-642).  The model keeps no host-side data toggle, so
 *     DATA0/DATA1 are cosmetic here - but they are still maintained per
 *     endpoint because a real device behind a real DWC2 checks them.
 *
 *  4. GRSTCTL: a read clears the self-clearing bits (686-691) while a write
 *     refuses to (766-769).  HSFTRST is missing from the read-clear list, so
 *     a host soft reset (bit 1) would stay set forever and hang any poll on
 *     it - this driver only ever sets CSFTRST (bit 0), which reads back 0 on
 *     the first read.  AHBIDLE is hard-wired 1 (736, 1253).
 *
 *  5. HPRT0 connect state comes from the QEMU port, not from the guest: the
 *     attach callback sets speed + CONNDET|CONNSTS and starts the SOF timer
 *     (412-462), and s->hprt0 is a union alias of the HPRT0 MMIO slot
 *     (hw/usb/hcd-dwc2.h:118-129), so reads observe it.  The guest cannot set
 *     ENA (911-913); ENA|ENACHG appear when RST falls with a device attached,
 *     at which moment the model also runs usb_port_reset() - detach, attach,
 *     usb_device_reset() (926-931, 942-947 and hw/usb/core.c:75-83).  Note
 *     the model treats ENA as write-1-to-clear as well (914-925), so change
 *     bits are cleared with a write that leaves ENA at 0.
 *
 *  6. Errors: STALL/BABBLE/XACTERR/etc. halt the channel (369-372), NAK on a
 *     control or bulk endpoint is retried by the model itself with the
 *     interrupt reported anyway (359-368), and completion clears CHENA and
 *     sets XFERCOMPL|CHHLTD (377-388).  HCINT is write-1-to-clear
 *     (1021-1027); HCCHAR.CHDIS forces a halt and sets CHHLTD (1008-1010,
 *     1044-1048).  HCCHAR.MPS == 0 is rejected outright (253-257) and, for
 *     transfers up to 1536 bytes, each transaction is clamped to MPS
 *     (265-271, 652-656); asking for more data than the endpoint sends is
 *     reported as babble (323-327), so bulk IN requests are sized to the
 *     endpoint's own MPS.
 *
 *  7. Channel retirement: if a packet goes async the model asserts when the
 *     same channel is re-enabled while it is still in flight (309), and
 *     CHDIS only touches registers - it cannot cancel an in-flight async
 *     packet.  Consequently any channel whose transfer timed out is retired
 *     for the rest of the run instead of being re-enabled; see ch_alloc().
 *
 *  8. Interrupts stay off on purpose: the controller IRQ line only rises when
 *     GINTSTS & GINTMSK with GAHBCFG.GLBL_INTR_EN set (70) and a channel only
 *     contributes through HCINT & HCINTMSK (122-131).  GINTMSK/HAINTMSK/
 *     HCINTMSK are left 0 and USB2_OTG_HS_IRQn is never enabled in the NVIC,
 *     so the polling design cannot be disturbed (and cannot be lost if the
 *     integrator later routes 178 differently).
 *
 *  9. Device addressing: the model looks the target up by HCCHAR.DEVADDR and
 *     refuses to find anything unless HPRT0.ENA is set (183-201), and the QEMU
 *     core applies SET_ADDRESS while processing the SETUP packet itself
 *     (hw/usb/desc.c:717-721), so the status stage of SET_ADDRESS already has
 *     to go out at the new address.
 *
 * 10. There is no direct root-port connection in this machine: the DWC2 model
 *     exposes one port (hw/usb/hcd-dwc2.c:696) and usb_claim_port() inserts a
 *     "usb-hub" device into a single-port controller's free slot when the
 *     first device claims it (hw/usb/bus.c:415-421).  Since the CDC gadget is
 *     realized at machine init, the topology the host sees is
 *     dwc2 -> usb-hub -> gadget, and the hub answers address 1.
 *     host_enumerate() therefore branches on the root device's bDeviceClass.
 *
 * 11. The hub is a filter on *addressing*, not on data: do_token_* resolves
 *     the target device by address through the root hub's find_device hook
 *     (hw/usb/core.c:157-167 -> hw/usb/hub.c), and dev-hub's hook skips every
 *     downstream port that lacks PORT_STAT_ENABLE (hw/usb/dev-hub.c:289-307).
 *     So the gadget is invisible until the hub port is enabled, which only
 *     SET_FEATURE(PORT_RESET) does (it resets the device, which is also the
 *     gadget model's only path to USBRST/ENUMDNE, and enables the port when a
 *     device is attached: 419-427).  Enumeration order is therefore forced:
 *     hub first, then power+reset the connected port, then the gadget.
 *
 * 12. The hub's own descriptors deviate from the spec in one byte: its
 *     HUB descriptor has bNbrPorts at offset 2, not 3 (its template at
 *     dev-hub.c:156-167 has no bDescLength byte and its handler patches
 *     offset 2, dev-hub.c:493), and it is fetched with a CLASS request
 *     (bmRequestType 0xa0, bRequest 0x06) because desc.c does not serve
 *     descriptor type 0x29 (desc.c:691-694 -> -1).  It has no bulk endpoints,
 *     so the hub is deliberately never SET_CONFIGURATIONed - bulk traffic
 *     bypasses the hub anyway (the HCD holds the gadget's device pointer).
 */

#include <string.h>

#include "board_n6.h"
#include "usb_host.h"

#include "FreeRTOS.h"
#include "task.h"

/*------------------------------------------------------------------+
 | Timing
 *------------------------------------------------------------------+*/

#define HOST_START_DELAY_MS 3000u   /* let the device side boot first  */
#define XFER_TIMEOUT_MS      100u   /* per transfer, per contract      */
#define PORT_WAIT_MS        1000u   /* CONNSTS after power-up          */
#define RESET_ENA_WAIT_MS    200u   /* ENA after the reset pulse       */
#define RESET_HOLD_MS         60u   /* > 10 ms drive time (USB 7.1.7.5)*/
#define ECHO_ROUNDS            6u   /* round-trips, 5 s apart          */
#define ECHO_ROUND_GAP_MS   5000u
#define ECHO_IN_RETRIES        8u   /* bulk IN attempts per round-trip */
#define ECHO_IN_RETRY_MS      50u

#define EP0_MPS_DEFAULT       64u   /* until bMaxPacketSize0 is known  */
/* Bulk IN is requested at the endpoint's own packet size, so the buffer has
 * to cover a full-size high-speed bulk packet as well: the model clamps a
 * transaction to HCCHAR.MPS (265-271) and reports a device that answers with
 * more than we offered as babble (323-327). */
#define RX_BUF_SIZE          512u   /* bulk IN request size cap        */
#define CFG_DESC_SIZE        256u

/* USB addresses on our root-port chain.  With the machine's auto-inserted
 * hub (hw/usb/bus.c:415-421 inserts "usb-hub" on a single-port controller
 * when the first device claims the port) the topology is
 * dwc2 root port -> hub -> gadget, so the hub takes address 1 and the gadget
 * address 2; without a hub the gadget keeps address 1. */
#define ADDR_UNADDRESSED      0u
#define ADDR_HUB              1u
#define ADDR_GADGET           2u

/* Hub class requests.  hw/usb/dev-hub.c matches the request as
 * (bmRequestType << 8) | bRequest (hw/usb/core.c:153-155) against
 * GetPortStatus 0xa300 / SetPortFeature 0x2300 / GetHubDescriptor 0xa006
 * (dev-hub.c:57-63), so the bmRequestType byte has to be exact: 0xa0 for the
 * device-directed class requests, 0xa3/0x23 for the port-directed ones.
 * Note GET_HUB_DESCRIPTOR is a CLASS request (0xa0), not a standard one, and
 * desc.c does not serve descriptor type 0x29 (desc.c:691-694 returns -1), so
 * the hub's own handler answers it. */
#define HUB_REQ_GET_STATUS        0x00u
#define HUB_REQ_CLEAR_FEATURE     0x01u
#define HUB_REQ_SET_FEATURE       0x03u
#define HUB_REQ_GET_DESCRIPTOR    0x06u
#define HUB_BMT_DEV_IN            0xa0u
#define HUB_BMT_PORT_IN           0xa3u
#define HUB_BMT_PORT_OUT          0x23u
#define HUB_DT_HUB                0x29u
#define HUB_DESC_READ            16u   /* header + bitmap for up to 8 ports */
#define HUB_MAX_PORTS             8u   /* MAX_PORTS in dev-hub.c:37         */
/* Port features (dev-hub.c:82-94) */
#define PORT_FEAT_CONNECTION      0u
#define PORT_FEAT_ENABLE          1u
#define PORT_FEAT_RESET           4u
#define PORT_FEAT_POWER           8u
#define PORT_FEAT_C_CONNECTION   16u
#define PORT_FEAT_C_RESET        20u
/* wPortStatus / wPortChange bits (dev-hub.c:65-80) */
#define PORT_STAT_CONNECTION   (1u << 0)
#define PORT_STAT_ENABLE       (1u << 1)
#define PORT_STAT_SUSPEND      (1u << 2)
#define PORT_STAT_OVERCURRENT  (1u << 3)
#define PORT_STAT_RESET        (1u << 4)
#define PORT_STAT_POWER        (1u << 8)
#define PORT_STAT_LOW_SPEED    (1u << 9)
#define PORT_STAT_HIGH_SPEED   (1u << 10)
#define PORT_CHG_CONNECTION    (1u << 16)
#define PORT_CHG_ENABLE        (1u << 17)
#define PORT_CHG_RESET         (1u << 20)
#define HUB_PORT_WAIT_MS        200u   /* bounded PORT_RESET poll window    */

/*------------------------------------------------------------------+
 | Registers (offsets from include/hw/usb/dwc2-regs.h)
 *------------------------------------------------------------------+*/

#define USBH_BASE  USB2_OTG_HS_BASE   /* 0x48080000 in the NS view */

#define R_GOTGCTL    0x000u
#define R_GAHBCFG    0x008u
#define R_GUSBCFG    0x00Cu
#define R_GRSTCTL    0x010u
#define R_GINTSTS    0x014u
#define R_GINTMSK    0x018u
#define R_GSNPSID    0x040u
#define R_GHWCFG2    0x048u
#define R_HPTXFSIZ   0x100u
#define R_HCFG       0x400u
#define R_HFIR       0x404u
#define R_HFNUM      0x408u
#define R_HPTXSTS    0x410u
#define R_HAINT      0x414u
#define R_HAINTMSK   0x418u
#define R_HPRT0      0x440u
#define R_HCCHAR(c)    (0x500u + 0x20u * (c))
#define R_HCSPLT(c)    (0x504u + 0x20u * (c))
#define R_HCINT(c)     (0x508u + 0x20u * (c))
#define R_HCINTMSK(c)  (0x50cu + 0x20u * (c))
#define R_HCTSIZ(c)    (0x510u + 0x20u * (c))
#define R_HCDMA(c)     (0x514u + 0x20u * (c))

#define DWC2_NUM_CHANNELS 8u

/* GAHBCFG */
#define A_GLB_INTR_EN     (1u << 0)
#define A_DMA_EN          (1u << 5)
/* GUSBCFG: TRDT from the 32 MHz PHY clock table (32-7=25); the model stores
 * GUSBCFG without looking at it, FORCEHOSTMODE keeps real silicon in host
 * role since the DK has no usable ID pin. */
#define U_TRDT(v)         (((v) & 0xfu) << 10)
#define U_FORCE_HOST      (1u << 29)
/* GRSTCTL - deliberately no HSFTRST (bit 1), see note 4 in the header. */
#define C_CORE_RESET      (1u << 0)
#define C_AHB_IDLE        (1u << 31)
/* GINTSTS - polled for information only */
#define I_SOF             (1u << 3)
#define I_PORT            (1u << 24)
#define I_HOST_CH         (1u << 25)
/* HCFG: buffered DMA (DESCDMA=0); RESVALID=2 is the model's reset value */
#define H_RESVALID(v)     (((v) & 0xffu) << 8)
#define HFIR_FS_FRAME     6000u
/* HPRT0 */
#define P_CONN_STS        (1u << 0)
#define P_CONN_DET        (1u << 1)
#define P_ENA             (1u << 2)
#define P_ENA_CHG         (1u << 3)
#define P_OVC_ACT         (1u << 4)
#define P_OVC_CHG         (1u << 5)
#define P_SUSP            (1u << 7)
#define P_RST             (1u << 8)
#define P_PWR             (1u << 12)
#define P_SPD(v)          (((v) & 3u) << 17)
#define P_SPD_HIGHS       0u
#define P_SPD_FULLS       1u
#define P_SPD_LOWS        2u
#define P_SPD_GET(r)      (((r) >> 17) & 3u)
#define P_CHANGE          (P_CONN_DET | P_ENA_CHG | P_OVC_CHG)
/* HCCHAR */
#define C_CHENA           (1u << 31)
#define C_CHDIS           (1u << 30)
#define C_DEVADDR(v)      (((v) & 0x7fu) << 22)
#define C_EPTYPE(v)       (((v) & 3u) << 18)
#define C_LSPD            (1u << 17)
#define C_EPDIR_IN        (1u << 15)
#define C_EPNUM(v)        (((v) & 0xfu) << 11)
#define C_MPS(v)          ((v) & 0x7ffu)
#define T_CTRL            0u
#define T_ISO             1u
#define T_BULK            2u
#define T_INTR            3u
/* HCTSIZ - PID in 30:29 as the model reads it (note 3) */
#define S_PID(v)          (((v) & 3u) << 29)
#define S_PID_DATA0       0u
#define S_PID_DATA1       2u
#define S_PID_SETUP       3u
#define S_PKTCNT(v)       (((v) & 0x3ffu) << 19)
#define S_XFERSIZE(v)     ((v) & 0x7ffffu)
#define S_XFERSIZE_MASK   0x7ffffu
/* HCINT */
#define N_XFERCOMPL       (1u << 0)
#define N_CHHLTD          (1u << 1)
#define N_AHBERR          (1u << 2)
#define N_STALL           (1u << 3)
#define N_NAK             (1u << 4)
#define N_ACK             (1u << 5)
#define N_NYET            (1u << 6)
#define N_XACTERR         (1u << 7)
#define N_BBLERR          (1u << 8)
#define N_FRMOVRUN        (1u << 9)
#define N_DATATGLERR      (1u << 10)
#define N_BNA             (1u << 11)
/* Bits that mean "this channel is finished, look at the reason". */
#define N_DONE            (N_XFERCOMPL | N_CHHLTD | N_STALL | N_BBLERR |      \
                           N_XACTERR | N_DATATGLERR | N_AHBERR |              \
                           N_FRMOVRUN | N_BNA)
#define N_FAULT           (N_STALL | N_BBLERR | N_XACTERR | N_DATATGLERR |    \
                           N_AHBERR | N_FRMOVRUN | N_BNA)

/* Core signature the model hard-codes (hcd-dwc2.c:1267); bits 31:16 are the
 * Synopsys "OT" vendor tag. */
#define GSNPSID_OT_MASK   0xffff0000u
#define GSNPSID_OT_TAG    0x4f540000u

static inline uint32_t hr(uint32_t off)
{
    return *(volatile uint32_t *) (USBH_BASE + off);
}

static inline void hw_(uint32_t off, uint32_t val)
{
    *(volatile uint32_t *) (USBH_BASE + off) = val;
}

/*------------------------------------------------------------------+
 | State / DMA buffers
 |
 | Every buffer the controller may DMA into is a 32-byte aligned
 | static: the transfer is described to the model by its physical
 | address in HCDMA and the machine maps the ITCM these live in into
 | system memory, which is what dma-mr is linked to.
 *------------------------------------------------------------------+*/

static uint8_t s_setup[8]        __attribute__((aligned(32)));
static uint8_t s_zlp[4]          __attribute__((aligned(32)));
static uint8_t s_dev_desc[18]    __attribute__((aligned(32)));
static uint8_t s_cfg_desc[CFG_DESC_SIZE] __attribute__((aligned(32)));
static uint8_t s_line_coding[7]  __attribute__((aligned(32))) = {
    /* 115200 8N1, little endian - best effort, the gadget may ignore it */
    0x00, 0xc2, 0x01, 0x00, 0x00, 0x00, 0x08
};
static uint8_t s_rx[RX_BUF_SIZE] __attribute__((aligned(32)));
static const uint8_t s_ping[5]   __attribute__((aligned(32))) = {
    'P', 'I', 'N', 'G', '\n'
};

static uint8_t  s_devaddr;                  /* address we send tokens to   */
static uint16_t s_ep0_mps = EP0_MPS_DEFAULT;
static bool     s_lspd;                     /* port says low-speed device  */
static uint8_t  s_comm_itf;                 /* CDC-ACM communication itf   */
static uint8_t  s_bulk_out_ep, s_bulk_in_ep;/* bEndpointAddress            */
static uint16_t s_bulk_out_mps, s_bulk_in_mps;
static bool     s_in_data1, s_out_data1;    /* bulk data toggle (note 3)   */
static uint32_t s_ch_next;                  /* rotating channel allocator  */
static uint32_t s_ch_retired;               /* channels with live packets  */
static uint32_t s_last_ints;                /* last HCINT for diagnostics  */

static uint8_t  s_hub_present;              /* root device is bDeviceClass 9 */
static uint8_t  s_hub_addr = ADDR_HUB;      /* address the hub answers to    */
static uint8_t  s_hub_ports;                /* bNbrPorts                     */
static uint8_t  s_gadget_addr = ADDR_GADGET;
static uint8_t  s_hub_desc[HUB_DESC_READ] __attribute__((aligned(32)));
static uint8_t  s_port_status[4] __attribute__((aligned(32)));

/*------------------------------------------------------------------+
 | Bounded waits
 *------------------------------------------------------------------+*/

/* Poll a register until (val & mask) == want.  Yields every millisecond:
 * mandatory, not politeness - the model completes async packets from a QEMU
 * bottom half (567-609) which only runs when the vCPU leaves the guest. */
static bool hwait(uint32_t off, uint32_t mask, uint32_t want,
                  uint32_t timeout_ms, uint32_t *last)
{
    TickType_t start = xTaskGetTickCount();

    for (;;) {
        uint32_t v = hr(off);
        if ((v & mask) == want) {
            if (last != NULL) {
                *last = v;
            }
            return true;
        }
        if ((xTaskGetTickCount() - start) >= pdMS_TO_TICKS(timeout_ms)) {
            if (last != NULL) {
                *last = v;
            }
            return false;
        }
        vTaskDelay(1);
    }
}

/*------------------------------------------------------------------+
 | Host channels
 *------------------------------------------------------------------+*/

/* Retire-on-timeout allocator: a channel whose transfer timed out may still
 * own an in-flight async packet, and re-enabling it would trip the model's
 * assert at hcd-dwc2.c:309 (note 7). */
static int ch_alloc(void)
{
    for (uint32_t i = 0; i < DWC2_NUM_CHANNELS; i++) {
        uint32_t ch = (s_ch_next + i) % DWC2_NUM_CHANNELS;
        if (!(s_ch_retired & (1u << ch))) {
            s_ch_next = (ch + 1u) % DWC2_NUM_CHANNELS;
            return (int) ch;
        }
    }
    return -1;
}

static void ch_release(int ch, bool timed_out)
{
    if (timed_out) {
        s_ch_retired |= 1u << (uint32_t) ch;
    }
}

static uint32_t chan_char(uint32_t type, uint32_t dir_in, uint32_t epnum,
                          uint16_t mps)
{
    uint32_t v = C_EPTYPE(type) | C_EPNUM(epnum) | C_MPS(mps) |
                 C_DEVADDR(s_devaddr);
    if (dir_in != USBH_DIR_OUT) {
        v |= C_EPDIR_IN;
    }
    if (s_lspd) {
        v |= C_LSPD;
    }
    return v;
}

/* One host-channel transaction, never more than one packet (the caller
 * chunks).  Returns true on XFERCOMPL with no fault; *actual carries the
 * bytes the model reported as moved. */
static bool chan_xfer(int ch, uint32_t hcchar, uint32_t pid, uint32_t pktcnt,
                      void *buf, uint32_t len, uint32_t timeout_ms,
                      uint32_t *actual)
{
    TickType_t start = xTaskGetTickCount();
    uint32_t ints = 0;

    *actual = 0;

    for (;;) {
        hw_(R_HCINT(ch), 0xffffffffu);          /* write-1-to-clear (1021-1027) */
        hw_(R_HCINTMSK(ch), 0u);                /* keep HAINT/IRQ quiet         */
        hw_(R_HCSPLT(ch), 0u);                  /* device sits on the root port */
        hw_(R_HCTSIZ(ch), S_PID(pid) | S_PKTCNT(pktcnt) | S_XFERSIZE(len));
        hw_(R_HCDMA(ch), (uint32_t) (uintptr_t) buf);
        hw_(R_HCCHAR(ch), hcchar);
        hw_(R_HCCHAR(ch), hcchar | C_CHENA);    /* 0->1 starts the transfer     */

        for (;;) {
            ints = hr(R_HCINT(ch));
            if (ints & N_DONE) {
                break;
            }
            if ((xTaskGetTickCount() - start) >= pdMS_TO_TICKS(timeout_ms)) {
                break;
            }
            /* NAK/ACK/NYET are not completions: the model retries NAK'd
             * control/bulk transfers itself (359-368), so keep waiting. */
            vTaskDelay(1);
        }

        if (!(ints & N_DONE) &&
            (xTaskGetTickCount() - start) < pdMS_TO_TICKS(timeout_ms)) {
            continue;   /* spurious: restart the token inside the window    */
        }

        /*
         * The model retires the channel when the device answers a bulk IN
         * with NAK (silicon would auto-retry up to HCCHAR.MC).  Real host
         * software re-arms the token until the endpoint has data; do the
         * same until the timeout budget runs out.
         */
        if ((ints & N_NAK) && !(ints & (N_XFERCOMPL | N_STALL | N_FAULT)) &&
            (xTaskGetTickCount() - start) < pdMS_TO_TICKS(timeout_ms)) {
            vTaskDelay(1);
            continue;
        }
        break;
    }

    s_last_ints = ints;

    if (!(ints & N_DONE)) {
        /* Force a halt (1008-1010) so the register state is clean, then
         * retire the channel: an async packet may still be in flight. */
        hw_(R_HCCHAR(ch), hcchar | C_CHDIS);
        (void) hwait(R_HCINT(ch), N_CHHLTD, N_CHHLTD, 20u, NULL);
        hw_(R_HCINT(ch), 0xffffffffu);
        s_last_ints = 0;                    /* timeout, not a device fault  */
        return false;
    }

    uint32_t left = hr(R_HCTSIZ(ch)) & S_XFERSIZE_MASK;
    *actual = (len >= left) ? (len - left) : 0;

    /* Make sure CHENA is down before this channel is used again (the model
     * clears it itself on completion, 377-388). */
    if (hr(R_HCCHAR(ch)) & C_CHENA) {
        hw_(R_HCCHAR(ch), hcchar | C_CHDIS);
    }
    hw_(R_HCINT(ch), ints | N_NAK);         /* clear the events we consumed */

    return (ints & N_XFERCOMPL) != 0 && (ints & N_FAULT) == 0;
}

static void xfer_fail(const char *what, int ch, uint32_t len)
{
    if (s_last_ints == 0) {
        console_printf("host: %s ch%u timed out after %u ms (%u bytes)\r\n",
                       what, (unsigned) ch, (unsigned) XFER_TIMEOUT_MS,
                       (unsigned) len);
    } else {
        console_printf("host: %s ch%u hcint=%08x\r\n", what,
                       (unsigned) ch, (unsigned) s_last_ints);
    }
}

/*------------------------------------------------------------------+
 | Control transfers
 *------------------------------------------------------------------+*/

int ctrl_xfer(const uint8_t setup[8], uint8_t dir, void *buf, uint32_t len)
{
    uint32_t moved = 0;
    uint32_t done = 0;
    uint32_t pktno = 0;
    int ch = ch_alloc();

    if (ch < 0) {
        console_printf("host: ctrl_xfer with no free channel\r\n");
        return -1;
    }
    if (dir != ((setup[0] >> 7) & 1u)) {
        console_printf("host: setup[%02x] direction disagrees with dir=%u\r\n",
                       setup[0], (unsigned) dir);
        return -1;
    }

    memcpy(s_setup, setup, sizeof s_setup);

    /* SETUP stage.  HCDMA points at our copy, not the caller's array, so the
     * controller always reads from known-aligned DMA-capable RAM. */
    if (!chan_xfer(ch, chan_char(T_CTRL, USBH_DIR_OUT, 0, s_ep0_mps),
                   S_PID_SETUP, 1u, s_setup, sizeof s_setup,
                   XFER_TIMEOUT_MS, &moved)) {
        xfer_fail("setup stage", ch, sizeof s_setup);
        ch_release(ch, s_last_ints == 0);
        return -1;
    }
    /* For an IN request the QEMU core latches SET_ADDRESS while processing
     * the SETUP packet (desc.c:717 runs from the SETUP dispatch).  A bare
     * SET_ADDRESS is an OUT request though: the core only runs
     * handle_control for it at the STATUS transaction (core.c SETUP_STATE_ACK),
     * so the status stage must still address the device at its old address
     * and we adopt the new one only afterwards. */
    bool set_address = (setup[0] == 0x00u && setup[1] == 0x05u);

    /* DATA stage: one packet per transaction, toggle alternating inside the
     * transfer, ending early on a short packet. */
    while (done < len) {
        uint32_t chunk = len - done;
        if (chunk > s_ep0_mps) {
            chunk = s_ep0_mps;
        }
        uint32_t pid = (pktno & 1u) ? S_PID_DATA1 : S_PID_DATA0;
        uint8_t *where = (uint8_t *) buf + done;

        if (!chan_xfer(ch, chan_char(T_CTRL, dir, 0, s_ep0_mps), pid, 1u,
                       where, chunk, XFER_TIMEOUT_MS, &moved)) {
            xfer_fail("data stage", ch, chunk);
            ch_release(ch, s_last_ints == 0);
            return -1;
        }
        done += moved;
        pktno++;
        if (moved < chunk) {
            break;                      /* short packet terminates stage    */
        }
    }

    /* STATUS stage: zero length, opposite direction, always DATA1
     * (USB 2.0 8.5.3; the model ignores the value, note 3). */
    if (!chan_xfer(ch, chan_char(T_CTRL, dir ^ 1u, 0, s_ep0_mps),
                   S_PID_DATA1, 1u, s_zlp, 0u, XFER_TIMEOUT_MS, &moved)) {
        xfer_fail("status stage", ch, 0u);
        ch_release(ch, s_last_ints == 0);
        return -1;
    }

    if (set_address) {
        s_devaddr = setup[2] & 0x7fu;
    }
    ch_release(ch, false);
    return (int) done;
}

/* Standard request helpers.  wValue/wIndex are byte-written so the same
 * table works for every request shape used here. */
static int std_request(uint8_t dir, uint8_t request, uint8_t value_lo,
                       uint8_t value_hi, uint8_t index_lo, uint8_t index_hi,
                       uint16_t length, void *buf)
{
    uint8_t setup[8] = {
        (uint8_t) (dir ? 0x80u : 0x00u), request, value_lo, value_hi,
        index_lo, index_hi, (uint8_t) (length & 0xffu),
        (uint8_t) (length >> 8)
    };
    return ctrl_xfer(setup, dir, buf, length);
}

static int class_request(uint8_t dir, uint8_t request, uint16_t value,
                         uint16_t index, void *buf, uint16_t length)
{
    uint8_t setup[8] = {
        (uint8_t) (dir ? 0xa1u : 0x21u), request, (uint8_t) value,
        (uint8_t) (value >> 8), (uint8_t) index, (uint8_t) (index >> 8),
        (uint8_t) length, (uint8_t) (length >> 8)
    };
    return ctrl_xfer(setup, dir, buf, length);
}

/*------------------------------------------------------------------+
 | Bulk transfers
 *------------------------------------------------------------------+*/

/* Chunked to one packet per transaction, with a per-endpoint data toggle
 * that persists across transfers and resets on bus reset /
 * SET_CONFIGURATION (USB 2.0 5.6.4). */
static int bulk_xfer(uint8_t dir_in, uint8_t epnum, uint16_t mps, void *buf,
                     uint32_t len, uint32_t timeout_ms)
{
    uint32_t done = 0;
    bool *toggle = dir_in ? &s_in_data1 : &s_out_data1;
    int ch = ch_alloc();

    if (ch < 0) {
        console_printf("host: bulk_xfer with no free channel\r\n");
        return -1;
    }
    if (mps == 0u) {
        mps = 1u;                     /* HCCHAR.MPS == 0 is rejected (253)  */
    }

    while (done < len) {
        uint32_t chunk = len - done;
        if (chunk > mps) {
            chunk = mps;
        }
        uint32_t moved = 0;
        uint32_t pid = *toggle ? S_PID_DATA1 : S_PID_DATA0;

        if (!chan_xfer(ch, chan_char(T_BULK, dir_in, epnum, mps), pid, 1u,
                       (uint8_t *) buf + done, chunk, timeout_ms, &moved)) {
            xfer_fail(dir_in ? "bulk in" : "bulk out", ch, chunk);
            ch_release(ch, s_last_ints == 0);
            return -1;
        }
        *toggle = !*toggle;
        done += moved;
        if (moved < chunk) {
            break;                      /* short packet ends the transfer   */
        }
    }

    ch_release(ch, false);
    return (int) done;
}

static void toggles_reset(void)
{
    s_in_data1 = false;
    s_out_data1 = false;
}

/*------------------------------------------------------------------+
 | bring-up
 *------------------------------------------------------------------+*/

int host_init(void)
{
    uint32_t hprt;
    uint32_t id = 0;

    board_usb2_host_power_init();

    for (uint32_t i = 0; i < 20u; i++) {   /* GSNPSID is a constant; this is
                                            * just a bounded settle window  */
        id = hr(R_GSNPSID);
        if ((id & GSNPSID_OT_MASK) == GSNPSID_OT_TAG) {
            break;
        }
        vTaskDelay(1);
    }
    if ((id & GSNPSID_OT_MASK) != GSNPSID_OT_TAG) {
        console_printf("HOST INIT FAIL gsnpdsid=%08x (no dwc2 host at %08x)\r\n",
                       (unsigned) id, (unsigned) USBH_BASE);
        return -1;
    }

    /* Core soft reset; CSFTRST reads back clear on the first read (686-691). */
    hw_(R_GRSTCTL, C_CORE_RESET);
    if (!hwait(R_GRSTCTL, C_CORE_RESET, 0u, 200u, NULL)) {
        console_printf("HOST INIT FAIL core soft reset stuck grstctl=%08x\r\n",
                       (unsigned) hr(R_GRSTCTL));
        return -1;
    }

    hw_(R_GAHBCFG, A_DMA_EN);            /* no A_GLB_INTR_EN: polled driver  */
    hw_(R_GUSBCFG, U_TRDT(25u) | U_FORCE_HOST);
    hw_(R_GINTMSK, 0u);                  /* IRQ line stays low (70)          */
    hw_(R_HAINTMSK, 0u);
    hw_(R_HCFG, H_RESVALID(2u));         /* buffered DMA, descriptor DMA off */
    hw_(R_HFIR, HFIR_FS_FRAME);          /* 1 kHz full-speed frame (ignored) */
    hw_(R_HPTXFSIZ, 16u);                /* periodic FIFO unused, but sized  */
    for (uint32_t ch = 0; ch < DWC2_NUM_CHANNELS; ch++) {
        hw_(R_HCINTMSK(ch), 0u);
        hw_(R_HCCHAR(ch), 0u);
        hw_(R_HCSPLT(ch), 0u);
    }
    s_devaddr = 0u;                      /* freshly reset device: address 0  */
    s_ep0_mps = EP0_MPS_DEFAULT;
    s_ch_next = 0u;
    s_ch_retired = 0u;
    toggles_reset();

    console_printf("host: dwc2 id=%08x ghwcfg2=%08x hprt0=%08x\r\n",
                   (unsigned) id, (unsigned) hr(R_GHWCFG2),
                   (unsigned) hr(R_HPRT0));

    /* Connect status is the QEMU port's, not ours (412-462). */
    if (!hwait(R_HPRT0, P_CONN_STS, P_CONN_STS, PORT_WAIT_MS, &hprt)) {
        console_printf("HOST INIT FAIL no device on port hprt0=%08x\r\n",
                       (unsigned) hprt);
        return -1;
    }

    /* Port reset: drive reset, then drop RST - the model then sets ENA|ENA_CHG
     * and runs usb_port_reset() over the device (926-947). */
    hprt = hr(R_HPRT0);
    hw_(R_HPRT0, (hprt & ~P_SUSP) | P_PWR | P_RST);
    vTaskDelay(pdMS_TO_TICKS(RESET_HOLD_MS));
    hw_(R_HPRT0, (hr(R_HPRT0) & ~P_RST) | P_PWR);

    if (!hwait(R_HPRT0, P_ENA, P_ENA, RESET_ENA_WAIT_MS, &hprt)) {
        console_printf("HOST RESET FAIL port not enabled hprt0=%08x\r\n",
                       (unsigned) hprt);
        return -1;
    }
    /* Clear the change bits with a write that leaves ENA at 0 - in this
     * model ENA is write-1-to-clear too (914-925). */
    hw_(R_HPRT0, (hprt & ~P_ENA) | P_PWR | P_CHANGE);

    s_lspd = (P_SPD_GET(hprt) == P_SPD_LOWS);
    s_devaddr = 0u;
    s_ep0_mps = EP0_MPS_DEFAULT;
    toggles_reset();                     /* bus reset resets the toggles     */

    console_printf("host: port enabled speed=%s hprt0=%08x hfnum=%08x\r\n",
                   s_lspd ? "low" :
                   (P_SPD_GET(hprt) == P_SPD_FULLS ? "full" : "high"),
                   (unsigned) hprt, (unsigned) hr(R_HFNUM));
    return 0;
}

/*------------------------------------------------------------------+
 | Enumeration
 *------------------------------------------------------------------+*/

static uint16_t le16(const uint8_t *p)
{
    return (uint16_t) (p[0] | ((uint16_t) p[1] << 8));
}

/* Walk the configuration blob.  With cdc_only clear, bulk endpoints from any
 * interface are accepted as a fallback. */
static bool parse_config(const uint8_t *d, uint32_t len, bool cdc_only)
{
    uint32_t i = 0;
    bool in_cdc = false;
    bool found = false;

    s_comm_itf = 0u;
    s_bulk_out_ep = 0u;
    s_bulk_in_ep = 0u;
    s_bulk_out_mps = 0u;
    s_bulk_in_mps = 0u;

    while (i + 1u < len) {
        uint32_t blen = d[i];
        uint8_t type = d[i + 1u];
        if (blen < 2u || i + blen > len) {
            break;                      /* truncated descriptor: stop here  */
        }

        if (type == 0x04u && blen >= 9u) {              /* INTERFACE        */
            uint8_t cls = d[i + 5u];
            in_cdc = (cls == 0x02u || cls == 0x0au);    /* comm or data     */
            if (cls == 0x02u) {
                s_comm_itf = d[i + 2u];
            }
        } else if (type == 0x0bu && blen >= 8u) {       /* IAD              */
            if (d[i + 7u] == 0x02u) {                   /* CDC class        */
                s_comm_itf = d[i + 4u];                 /* bFirstInterface  */
            }
        } else if (type == 0x05u && blen >= 7u) {       /* ENDPOINT         */
            if (!cdc_only || in_cdc) {
                uint8_t ep = d[i + 2u];
                uint16_t mps = (uint16_t) (le16(&d[i + 4u]) & 0x7ffu);
                if ((d[i + 3u] & 0x03u) == 0x02u) {     /* bulk             */
                    if ((ep & 0x80u) != 0u) {
                        if (s_bulk_in_ep == 0u) {
                            s_bulk_in_ep = ep;
                            s_bulk_in_mps = mps;
                            found = true;
                        }
                    } else if (s_bulk_out_ep == 0u) {
                        s_bulk_out_ep = ep;
                        s_bulk_out_mps = mps;
                        found = true;
                    }
                }
            }
        }
        i += blen;
    }

    return found;
}

static int get_descriptor(uint16_t value, uint16_t index, uint8_t *buf,
                          uint16_t want, uint16_t cap)
{
    if (want > cap) {
        return -1;
    }
    return std_request(USBH_DIR_IN, 0x06u, (uint8_t) value,
                       (uint8_t) (value >> 8), (uint8_t) index, (uint8_t) (index >> 8),
                       want, buf);
}

/*------------------------------------------------------------------+
 | Hub on the root port (hw/usb/dev-hub.c)
 *------------------------------------------------------------------+*/

/* Class request to the hub.  Leaves s_devaddr on the hub address (the hub
 * answers every one of these, and ctrl_xfer() only uses s_devaddr for the
 * token address). */
static int hub_request(uint8_t bmt, uint8_t request, uint16_t value,
                       uint16_t index, void *buf, uint16_t len)
{
    uint8_t setup[8] = {
        bmt, request, (uint8_t) value, (uint8_t) (value >> 8),
        (uint8_t) index, (uint8_t) (index >> 8), (uint8_t) len,
        (uint8_t) (len >> 8)
    };

    s_devaddr = s_hub_addr;
    return ctrl_xfer(setup, (bmt & 0x80u) != 0u ? USBH_DIR_IN : USBH_DIR_OUT,
                     buf, len);
}

static int hub_get_port_status(uint8_t port, uint16_t *status,
                               uint16_t *change)
{
    int n = hub_request(HUB_BMT_PORT_IN, HUB_REQ_GET_STATUS, 0u, port,
                        s_port_status, (uint16_t) sizeof s_port_status);
    if (n < 4) {
        console_printf("host: get_port_status(port %u) n=%d\r\n",
                       (unsigned) port, n);
        return -1;
    }
    *status = le16(s_port_status);
    *change = le16(&s_port_status[2]);
    return 0;
}

static int hub_set_port_feature(uint8_t port, uint16_t feature)
{
    if (hub_request(HUB_BMT_PORT_OUT, HUB_REQ_SET_FEATURE, feature, port,
                    NULL, 0u) < 0) {
        console_printf("host: set_port_feature(port %u, feature %u) failed\r\n",
                       (unsigned) port, (unsigned) feature);
        return -1;
    }
    return 0;
}

/* Hub descriptor -> bNbrPorts.  QEMU puts it at offset 2 (its template has no
 * bDescLength byte, dev-hub.c:156-167, patched at 493); accept the spec
 * offset 3 as well so a spec-exact hub also works. */
static int hub_get_descriptor(void)
{
    int n = hub_request(HUB_BMT_DEV_IN, HUB_REQ_GET_DESCRIPTOR,
                        (uint16_t) (HUB_DT_HUB << 8), 0u, s_hub_desc,
                        HUB_DESC_READ);
    if (n < 4) {
        console_printf("HOST HUB FAIL get hub descriptor n=%d\r\n", n);
        return -1;
    }
    s_hub_ports = s_hub_desc[2];
    if (s_hub_ports < 1u || s_hub_ports > HUB_MAX_PORTS) {
        s_hub_ports = s_hub_desc[3];
    }
    if (s_hub_ports < 1u || s_hub_ports > HUB_MAX_PORTS) {
        console_printf("HOST HUB FAIL bad bNbrPorts (%u,%u)\r\n",
                       (unsigned) s_hub_desc[2], (unsigned) s_hub_desc[3]);
        return -1;
    }
    return 0;
}

/* Lowest port number that reports a connection (wIndex is 1-based). */
static int hub_find_port(void)
{
    uint8_t port;

    for (port = 1u; port <= s_hub_ports; port++) {
        uint16_t st = 0, chg = 0;

        if (hub_get_port_status(port, &st, &chg) != 0) {
            continue;
        }
        console_printf("host: hub port %u status=%04x change=%04x\r\n",
                       (unsigned) port, (unsigned) st, (unsigned) chg);
        if ((st & PORT_STAT_CONNECTION) != 0u) {
            return (int) port;
        }
    }
    console_printf("HOST HUB FAIL no connected port on %u ports\r\n",
                   (unsigned) s_hub_ports);
    return -1;
}

/* Power the port and reset the device behind it.
 *
 * This is what makes the gadget reachable at all: the hub's find_device hook
 * skips ports without PORT_STAT_ENABLE (dev-hub.c:289-307) and only
 * SET_FEATURE(PORT_RESET) enables a port - it runs usb_device_reset() on the
 * downstream device (the gadget model's USBRST/ENUMDNE event, its only source)
 * and then sets ENABLE while clearing PORT_STAT_RESET synchronously, so the
 * poll below is a formality here but required on silicon (419-427).
 * PORT_POWER only has an effect when the hub is created with the port-power
 * property, default off (428-434, 669-670); it is sent anyway because real
 * hubs need power before reset. */
static int hub_power_reset_port(uint8_t port)
{
    uint16_t st = 0, chg = 0;
    TickType_t start;

    if (hub_set_port_feature(port, PORT_FEAT_POWER) != 0) {
        console_printf("HOST HUB FAIL port %u power\r\n", (unsigned) port);
        return -1;
    }
    if (hub_get_port_status(port, &st, &chg) != 0 ||
        (st & PORT_STAT_CONNECTION) == 0u) {
        console_printf("HOST HUB FAIL port %u not connected status=%04x\r\n",
                       (unsigned) port, (unsigned) st);
        return -1;
    }
    if (hub_set_port_feature(port, PORT_FEAT_RESET) != 0) {
        console_printf("HOST HUB FAIL port %u reset\r\n", (unsigned) port);
        return -1;
    }
    start = xTaskGetTickCount();
    for (;;) {
        if (hub_get_port_status(port, &st, &chg) != 0) {
            console_printf("HOST HUB FAIL port %u status after reset\r\n",
                           (unsigned) port);
            return -1;
        }
        if ((st & PORT_STAT_RESET) == 0u) {
            break;
        }
        if ((xTaskGetTickCount() - start) >= pdMS_TO_TICKS(HUB_PORT_WAIT_MS)) {
            console_printf("HOST HUB FAIL port %u reset stuck status=%04x\r\n",
                           (unsigned) port, (unsigned) st);
            return -1;
        }
        vTaskDelay(1);
    }
    if ((st & PORT_STAT_ENABLE) == 0u) {
        console_printf("HOST HUB FAIL port %u not enabled status=%04x\r\n",
                       (unsigned) port, (unsigned) st);
        return -1;
    }
    console_printf("host: hub port %u enabled gadget (status=%04x)\r\n",
                   (unsigned) port, (unsigned) st);
    return 0;
}

/*------------------------------------------------------------------+
 | Enumeration steps shared by both topologies
 *------------------------------------------------------------------+*/

static void adopt_ep0_mps(void)
{
    uint16_t mps0 = s_dev_desc[7];

    if (mps0 == 8u || mps0 == 16u || mps0 == 32u || mps0 == 64u) {
        s_ep0_mps = mps0;
    } else {
        console_printf("host: odd bMaxPacketSize0=%u, using %u\r\n",
                       (unsigned) mps0, (unsigned) EP0_MPS_DEFAULT);
        s_ep0_mps = EP0_MPS_DEFAULT;
    }
}

/* 8-byte device descriptor slice at the address s_devaddr currently holds. */
static int read_device_slice(const char *who)
{
    int n = get_descriptor(0x0100u, 0u, s_dev_desc, 8u, sizeof s_dev_desc);

    if (n < 8) {
        console_printf("HOST ENUM FAIL %s get device(8) n=%d\r\n", who, n);
        return -1;
    }
    adopt_ep0_mps();
    return 0;
}

static int read_device_desc_full(const char *who, uint16_t *vid,
                                 uint16_t *pid, uint8_t *cls)
{
    int n = get_descriptor(0x0100u, 0u, s_dev_desc,
                           (uint16_t) sizeof s_dev_desc,
                           (uint16_t) sizeof s_dev_desc);

    if (n < (int) sizeof s_dev_desc) {
        console_printf("HOST ENUM FAIL %s get device(18) n=%d\r\n", who, n);
        return -1;
    }
    *cls = s_dev_desc[4];
    *pid = le16(&s_dev_desc[6]);
    *vid = le16(&s_dev_desc[8]);
    return 0;
}

static int read_config_desc(const char *who)
{
    uint16_t total;
    int n;

    n = get_descriptor(0x0200u, 0u, s_cfg_desc, 9u, CFG_DESC_SIZE);
    if (n < 9) {
        console_printf("HOST ENUM FAIL %s get config header n=%d\r\n", who, n);
        return -1;
    }
    total = le16(&s_cfg_desc[2]);
    if (total < 9u || total > CFG_DESC_SIZE) {
        console_printf("HOST ENUM FAIL %s wTotalLength=%u out of range\r\n",
                       who, (unsigned) total);
        return -1;
    }
    n = get_descriptor(0x0200u, 0u, s_cfg_desc, total, CFG_DESC_SIZE);
    if (n < (int) total) {
        console_printf("HOST ENUM FAIL %s get config(%u) n=%d\r\n",
                       who, (unsigned) total, n);
        return -1;
    }
    return 0;
}

/* SET_ADDRESS is broadcast traffic: the SETUP stage has to go to the address
 * the device answers to right now (0 for a fresh device) while the status
 * stage has to go to the new one, because the QEMU core applies the new
 * address while processing the SETUP packet (desc.c:717-721).  ctrl_xfer()
 * does exactly that. */
static int set_address(uint8_t new_addr)
{
    if (std_request(USBH_DIR_OUT, 0x05u, new_addr, 0u, 0u, 0u, 0u, NULL) < 0) {
        console_printf("HOST ENUM FAIL set address %u\r\n",
                       (unsigned) new_addr);
        return -1;
    }
    return 0;
}

/* Configuration descriptor, CDC-ACM bulk endpoints, SET_CONFIGURATION.
 * s_devaddr must already be the gadget's address; vid/pid are its identity for
 * the PASS line. */
static int gadget_start(uint16_t vid, uint16_t pid)
{
    bool cdc_only = true;
    uint16_t total;
    int n;

    if (read_config_desc("gadget") != 0) {
        return -1;
    }
    total = le16(&s_cfg_desc[2]);
    parse_config(s_cfg_desc, total, cdc_only);
    if (s_bulk_out_ep == 0u || s_bulk_in_ep == 0u) {
        cdc_only = false;
        parse_config(s_cfg_desc, total, cdc_only);
    }
    if (s_bulk_out_ep == 0u || s_bulk_in_ep == 0u) {
        console_printf("HOST ENUM FAIL no bulk endpoints in config\r\n");
        return -1;
    }

    n = std_request(USBH_DIR_OUT, 0x09u, s_cfg_desc[5], 0u, 0u, 0u, 0u, NULL);
    if (n < 0) {
        console_printf("HOST ENUM FAIL set config n=%d\r\n", n);
        return -1;
    }

    toggles_reset();
    s_devaddr = s_gadget_addr;
    console_printf("HOST ENUM PASS vid=%04x pid=%04x\r\n",
                   (unsigned) vid, (unsigned) pid);
    console_printf("host: topology=%s addr=%u\r\n",
                   s_hub_present != 0u ? "dwc2->hub->gadget" : "dwc2->gadget",
                   (unsigned) s_gadget_addr);
    console_printf("host: cdc comm=%u bulk_out=0x%02x/%u bulk_in=0x%02x/%u\r\n",
                   (unsigned) s_comm_itf,
                   (unsigned) s_bulk_out_ep, (unsigned) s_bulk_out_mps,
                   (unsigned) s_bulk_in_ep, (unsigned) s_bulk_in_mps);
    return 0;
}

int host_enumerate(void)
{
    uint16_t vid = 0, pid = 0;
    uint8_t cls = 0;
    int port;

    /* dwc2 root port -> usb-hub -> CDC gadget (note 10).  Enumerate whatever
     * answers at address 0 and branch on its class: a hub has to be powered
     * and its port reset before the gadget even exists as far as the host
     * controller is concerned (note 11). */
    s_devaddr = ADDR_UNADDRESSED;
    s_hub_present = 0u;
    s_hub_ports = 0u;
    s_ep0_mps = EP0_MPS_DEFAULT;

    if (read_device_slice("root") != 0) {
        return -1;
    }
    if (set_address(ADDR_HUB) != 0) {
        return -1;
    }
    if (read_device_desc_full("root", &vid, &pid, &cls) != 0) {
        return -1;
    }

    if (cls != 0x09u) {
        /* No hub in the path: this device is the gadget. */
        s_gadget_addr = ADDR_HUB;
        return gadget_start(vid, pid);
    }

    s_hub_present = 1u;
    s_hub_addr = ADDR_HUB;
    if (hub_get_descriptor() != 0) {
        return -1;
    }
    console_printf("HOST HUB PASS ports=%u vid=%04x pid=%04x\r\n",
                   (unsigned) s_hub_ports, (unsigned) vid, (unsigned) pid);
    /* The hub is deliberately left unconfigured (note 12): bulk tokens are
     * resolved by the host controller straight to the gadget's device object,
     * so only the hub's port-ENABLE gate matters. */

    port = hub_find_port();
    if (port < 0) {
        return -1;
    }
    if (hub_power_reset_port((uint8_t) port) != 0) {
        return -1;
    }

    /* The port reset dropped the gadget into DEFAULT with address 0. */
    s_devaddr = ADDR_UNADDRESSED;
    s_ep0_mps = EP0_MPS_DEFAULT;
    if (read_device_slice("gadget") != 0) {
        return -1;
    }
    if (set_address(ADDR_GADGET) != 0) {
        return -1;
    }
    s_gadget_addr = ADDR_GADGET;
    /* Re-read the whole device descriptor at the gadget's own address: the
     * PASS line reports the gadget's identity, not the hub's. */
    if (read_device_desc_full("gadget", &vid, &pid, &cls) != 0) {
        return -1;
    }
    return gadget_start(vid, pid);
}

/*------------------------------------------------------------------+
 | CDC-ACM round-trip
 *------------------------------------------------------------------+*/

int host_cdc_roundtrip(void)
{
    uint32_t want;
    int n;

    /* Line coding is advisory; a device without CDC-ACM line coding is not a
     * reason to stop, so its failure is reported as a note, not a FAIL. */
    n = class_request(USBH_DIR_OUT, 0x20u, 0u, s_comm_itf, s_line_coding,
                      sizeof s_line_coding);
    if (n < 0) {
        console_printf("host: set_line_coding skipped\r\n");
    }

    /* SET_CONTROL_LINE_STATE: DTR (and RTS) - a CDC gadget usually refuses to
     * talk to a host that has not opened the "terminal". */
    n = class_request(USBH_DIR_OUT, 0x22u, 0x03u, s_comm_itf, NULL, 0u);
    if (n < 0) {
        console_printf("HOST CDC FAIL set_control_line_state itf=%u\r\n",
                       (unsigned) s_comm_itf);
        return -1;
    }

    /* Bulk OUT. */
    n = bulk_xfer(USBH_DIR_OUT, (uint8_t) (s_bulk_out_ep & 0x0fu),
                  s_bulk_out_mps, (void *) s_ping, sizeof s_ping,
                  XFER_TIMEOUT_MS);
    if (n != (int) sizeof s_ping) {
        console_printf("HOST ECHO FAIL out=%d expected=%u\r\n", n,
                       (unsigned) sizeof s_ping);
        return -1;
    }

    /* Bulk IN.  Ask for the endpoint's own packet size: the model clamps each
     * transaction to HCCHAR.MPS (265-271) and reports a device that sends
     * more than we offered as babble (323-327). */
    want = s_bulk_in_mps;
    if (want == 0u || want > RX_BUF_SIZE) {
        want = RX_BUF_SIZE;
    }
    for (uint32_t attempt = 0; attempt < ECHO_IN_RETRIES; attempt++) {
        n = bulk_xfer(USBH_DIR_IN, (uint8_t) (s_bulk_in_ep & 0x0fu),
                      (uint16_t) want, s_rx, want, XFER_TIMEOUT_MS);
        if (n >= 4) {
            break;
        }
        if (n < 0) {
            /* The channel was retired above; keep trying on the next one
             * until the attempt budget runs out. */
            vTaskDelay(pdMS_TO_TICKS(ECHO_IN_RETRY_MS));
            continue;
        }
        if ((uint32_t) n < want) {
            break;                      /* short packet: that is the echo   */
        }
        vTaskDelay(pdMS_TO_TICKS(ECHO_IN_RETRY_MS));
    }

    if (n >= 4 && memcmp(s_rx, "PING", 4) == 0) {
        console_printf("HOST ECHO PASS got=%.4s\r\n", (const char *) s_rx);
        return 0;
    }

    console_printf("HOST ECHO FAIL n=%d bytes=%02x %02x %02x %02x\r\n", n,
                   n >= 1 ? s_rx[0] : 0, n >= 2 ? s_rx[1] : 0,
                   n >= 3 ? s_rx[2] : 0, n >= 4 ? s_rx[3] : 0);
    return -1;
}

/*------------------------------------------------------------------+
 | Task
 *------------------------------------------------------------------+*/

void usb_host_task(void *param)
{
    (void) param;

    /* The device side (USB1 / TinyUSB) boots first; give it, and the model's
     * own port attach, a head start before this task touches USB2. */
    vTaskDelay(pdMS_TO_TICKS(HOST_START_DELAY_MS));

    console_printf("host: probing USB2 OTG_HS (polled, no irq)\r\n");

    if (host_init() == 0 && host_enumerate() == 0) {
        for (uint32_t round = 0; round < ECHO_ROUNDS; round++) {
            (void) host_cdc_roundtrip();
            if (round + 1u < ECHO_ROUNDS) {
                vTaskDelay(pdMS_TO_TICKS(ECHO_ROUND_GAP_MS));
            }
        }
    }

    console_printf("host: done (%u channels retired)\r\n",
                   (unsigned) __builtin_popcount(s_ch_retired));
    vTaskDelete(NULL);
}
