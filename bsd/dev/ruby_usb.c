/*
 * Ruby (MT6877) USB-ECM driver.
 * Portions derived from and adapted after the agate fork's USB-ECM line
 * (qmu/park shapes, EP0 ordering); localized changes and boundaries are
 * tracked in the project documentation.
 *
 * IP power/reset + U2/U3 PHY + IDDIG/D+ pull-up + PS5169 + device
 * soft-connect, followed by a polling EP0 enumeration path with minimal
 * device/config/string descriptors.  No IRQ, no DMA, no non-control
 * endpoints; it is a bring-up step, not a USB function driver.
 *
 * Boot arg: rubyusb=1 enables.  Default 0 keeps topaz/sweet builds safe;
 * rubydump=1 additionally dumps the handoff state (PE_state/DT and
 * IPPC/MAC/PHY registers) to SWEETLOG.  rubyep2log=0 (0146a) leaves the
 * EP2 IN log QMU unconfigured; the EP0 0x2A console path and the EP2 OUT
 * command path are unchanged.  0146a-qmu stops both QMUs with a bounded
 * wait before it touches their rings; RX empty/CS/LEN events recover with
 * stop/reset/start instead of bypassing the GPD the QMU may still own.
 * 0147 adds the 0x40/0x2E command channel: one line per control OUT,
 * a seq/done marker, caps in 0x2B, and a single-slot cooperative runner
 * in the 1 ms thread; the legacy EP2 OUT parser stays as a fallback.
 * the Qualcomm DWC3/ECM driver in sweet_usb.c is not used by ruby.
 */

/*
 * Acknowledgements / 致谢
 *
 * The MTU3/QMU and U2 PHY work in this file was developed against public
 * documentation (including upstream device tree bindings) and cross-checked
 * with the MediaTek vendor mtu3/phy-mtk-tphy drivers (Linux 4.19, GPL-2.0)
 * and the upstream Linux mtu3 driver (GPL-2.0), especially commit 5aba179c34
 * ("usb: mtu3: fix the failure of qmu stop") by Chunfeng Yun (MediaTek),
 * reported by Min Guo.  The HS TX eye fields (vrt/term/rev6/disc; the field
 * earlier described as "pre-emphasis" is PHY REV6) follow the upstream
 * device-tree bindings and the board ruby-mt6877.dtsi values; the QMU stop
 * path uses the double TX_FLUSHFIFO sequence from that commit.  Those trees
 * are references only and are not included in this repository.  This file is
 * original XNU glue and remains under APSL 2.0 as part of the XNU patches.
 *
 * 本文件中的 MTU3/QMU 与 U2 PHY 工作依据公开文档（包括上游设备树 YAML
 * 绑定）开发，并与 MediaTek 厂商 mtu3/phy-mtk-tphy 驱动（Linux 4.19，
 * GPL-2.0）及上游 Linux mtu3 驱动（GPL-2.0）交叉核对，特别是
 * Chunfeng Yun（MediaTek）的 5aba179c34（"usb: mtu3: fix the failure of
 * qmu stop"，Min Guo 报告）。HS TX 眼图字段（vrt/term/rev6/disc；此前
 * 称为 "pre-emphasis" 的字段实为 PHY REV6）遵循上游设备树绑定和板级
 * ruby-mt6877.dtsi 取值；QMU stop 路径采用该 commit 的双 TX_FLUSHFIFO
 * 序列。上述源码仅作参考，未包含在本仓库中；本文件为原创 XNU 胶水实现，
 * 作为 XNU 补丁的一部分仍按 APSL 2.0 发布。
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)

#include <sys/param.h>
#include <sys/systm.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <machine/machine_routines.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>
/* 0225: TX3 CSR forward for EP3 (0x83) NAK-enable */
#include <pexpert/pexpert.h>
#include <pexpert/device_tree.h>

#include "ruby_probe.h"
#include "ruby_battery.h"
#include "ruby_usb_plat.h"
#include "ruby_usb_mac.h"
#include "ruby_usb_port.h"
#include "ruby_usb_gadget.h"
#include "ruby_usb_config.h"
#include "ruby_usb_ep_test.h"

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);


/* PS5169 enable: GPIO121, bank 3 */
#define GPIO_PINMUX_121 0x03f0
#define GPIO_DIR3       0x0030
#define GPIO_DO3        0x0130
#define GPIO121_BIT     (1u << 25)



#define RUBY_IRQ_EPI_SET (EPISR_EP0ISR | EPISR_SETUPEND)

/* EP0 responses are copied here: handler buffers may live on the stack. */
#include "ruby_usb_io.h"
#include "ruby_ecm.h"
#include "ruby_usb_ep.h"
#include "ruby_usb_qmu.h"

extern uint8_t ruby_ecm_alt;   /* gadget SET_INTERFACE */

/* 0147: one command line, both on EP2 OUT and EP0 0x2E. */

/*
 * Inline window for one EP0 packet: 15 x 10 us covers a high-speed
 * microframe (125 us) plus slack for the IN token that follows it.
 */




struct ruby_evt ruby_events[RUBY_TRACE_MAX];
uint32_t ruby_event_count;
uint32_t ruby_event_overflow;

/* Minimal USB2 device: no interfaces other than the default one.
 * 0218: config descriptor is built from ruby_eps[] (see ruby_build_cfg_desc);
 * the old static table is retired to avoid bNumEndpoints drift. */
static const uint8_t ruby_dev_desc_base[18] = {
    18, 1, 0x00, 0x02, 0x00, 0x00, 0x00, 64,
    0x09, 0x12, 0x02, 0x00, 0x11, 0x02,
    1, 2, 3, 1
};
/*
 * 0301: per-boot copy.  Profile 2 rewrites the class triple to
 * 0xEF/0x02/0x01 (explicit composite); profiles 0/1 keep 0/0/0.
 */
uint8_t ruby_dev_desc[18];
int ruby_winusb_mode;
int ruby_usb_hotplug_on;
int ruby_susp_on;

const uint8_t ruby_str_lang[4] = { 4, 3, 0x09, 0x04 };
const uint8_t ruby_str_mfg[10] = {
    10, 3, 'r', 0, 'u', 0, 'b', 0, 'y', 0
};
const uint8_t ruby_str_prod[24] = {
    24, 3, 'r', 0, 'u', 0, 'b', 0, 'y', 0, ' ', 0,
    'U', 0, 'S', 0, 'B', 0, ' ', 0, 'P', 0, '2', 0
};
/* 0332i: MS OS 1.0 OS string for WCID (vendor code 0x01) */
const uint8_t ruby_str_msft[18] = {
    18, 3, 'M', 0, 'S', 0, 'F', 0, 'T', 0, '1', 0, '0', 0, '0', 0,
    0x01, 0x00
};
static const uint8_t ruby_str_ser_base[10] = {
    10, 3, '0', 0, '0', 0, '0', 0, '1', 0
};
/*
 * 0301: the serial digit follows ruby_enum (0000/0001/0002).  A distinct
 * serial makes each profile a separate Windows device instance, so a
 * stale usbccgp or WinUSB binding on VID_1209:PID_0002 cannot poison the
 * next profile's test.  Profile 1 keeps the historical "0001".
 */
uint8_t ruby_str_ser[10];

uint8_t ruby_config;
volatile uint32_t ruby_cfg_seen;
vm_offset_t ruby_mac_base;
vm_offset_t ruby_ippc_base;
vm_offset_t ruby_phy_base;
static vm_offset_t ruby_gpio_base;
static vm_offset_t ruby_ifrao_base;
/* 0199: clock-audit regions (probe read-only). */
static vm_offset_t ruby_topckgen_base;
static vm_offset_t ruby_apmixed_base;
uint32_t ruby_probe_enabled;
uint32_t ruby_ep2log_on = 1;
volatile uint32_t ruby_probe_wr_pending;
uint32_t ruby_probe_wr_pa;
static char ruby_cmd_buf[RUBY_CMD_MAX];
uint32_t ruby_cmd_len;
uint32_t ruby_cmd_count;
uint32_t ruby_cmd_errors;
/*
 * 0147: one-slot EP0 command channel (0x40/0x2E).  The data stage copies
 * one line here; the 1 ms EP0 thread runs it from ruby_cmd_tick(), not
 * from the EP0/RX handler, so a command cannot re-enter the service loop.
 */
char ruby_cmd_line[RUBY_CMD_MAX + 1];
uint32_t ruby_cmd_out_pending;
uint32_t ruby_cmd_out_len;
uint32_t ruby_cmd_out_seq;
uint32_t ruby_cmd_pending;
uint32_t ruby_cmd_seq_pending;
uint32_t ruby_cmd_seq_active;
uint32_t ruby_cmd_busy;
uint32_t ruby_cmd_done;
uint32_t ruby_cmd_busy_rejects;
/*
 * Milliseconds since the USB probe started.  The window counts it from its
 * own tick, the resident thread keeps counting at 1 ms per iteration, so
 * the trace and the log lines share one timeline that the host can anchor
 * on the connect event.
 */
volatile uint32_t ruby_ms;
volatile uint32_t ruby_enum_assist_until;
/*
 * 0196: IRQ service (rubyusbirq=1).  EP0 + MAC2/reset move to the
 * RubyUSBIntService workloop (INTID160); the 1 ms thread keeps command
 * execution, EP2 polls and the attach/heartbeat work.  The reset two-beat
 * state lives at file scope so the workloop pass can see the pending
 * beat; behavior is identical to the old function statics.  The event
 * source count is a merged notification, so the pass keeps its own
 * per-group counters for the run card.
 */
int ruby_irq_mode;
uint32_t ruby_rst_seen;
uint32_t ruby_rst_armed;
volatile uint32_t ruby_irq_passes;
volatile uint32_t ruby_irq_mac2;
volatile uint32_t ruby_irq_bmu;
volatile uint32_t ruby_irq_resume;
volatile uint32_t ruby_irq_suspend;
volatile uint32_t ruby_irq_idle;
volatile uint32_t ruby_irq_fused;
volatile uint32_t ruby_irq_requeues;
volatile uint32_t ruby_irq_reattach_req;
volatile uint32_t ruby_irq_reattach_done;

/*
 * 0218: EP array + composite descriptor (Linux usb_function analogue).
 * RUBY_EP_MAX = 16 (MTU3 hardware limit). Each EP owns its queue under
 * lck_spin_t: enqueue/release runs under lock; the descriptor blob is
 * assembled from the EP table instead of a hand-kept static array, so
 * wTotalLength / bNumEndpoints can no longer desync.
 */
/* 0329a: EP constants/structs live in ruby_usb_ep.h. */
/* Function descriptor fragment: one function may own several interfaces
 * (e.g. CDC-ACM: Iface0 Comm/IFace1 Data). Desc pointers are to const
 * bytes inside a single function blob; bNumEndpoints is derived. */
/* 0221: one req per TX GPD slot (1:1, no SG). Caller owns rq storage. */
#ifndef RUBY_GPD_NUM
#define RUBY_GPD_NUM 64
#endif
static struct ruby_req ruby_xfer_reqs[RUBY_GPD_NUM];
/* 0329a: EP lock group and core helpers live in ruby_usb_ep.c. */

/* Build the composite configuration descriptor from the EP table.
 * USB 2.0 9.6.5 order: Config (9B) -> Interface(s) (9B each) -> Endpoint (7B each).
 * Interface MUST precede endpoints; wTotalLength covers all three.
 * 0224: CDC-ACM takes two interfaces when rubyusbcmd=1 (boot arg):
 *   Iface0 (Comm, 0x02/0x00/0x00): 1 Interrupt IN 0x81 mps16 int16
 *   Iface1 (Data, 0x0A/0x00/0x00): Bulk OUT 0x01 mps64 + Bulk IN 0x81 mps512
 * Vendor mode (default): single vendor 0xFF interface (0223 shape).
 */
int ruby_acm_cmd;  /* rubyusbcmd=1 enables CDC-ACM descriptors */
/* 0301: zero-build enumeration/ZLP axes (cmdline selected). */
int ruby_enum_profile = 1;   /* 0 vendor, 1 ACM, 2 ACM-composite, 3 ruby CDC-ECM */
int ruby_zlp_en;             /* 0 = no ACM echo ZLP (0301 default) */
/* 0302: echo behaviour is independent of the declared descriptor class. */
int ruby_echo_en;
/* 0303: TX endpoint/FIFO A/B axes (defaults keep the EP1 behaviour). */
static int ruby_tx_ep_sel = 1;
uint8_t ruby_tx_ep_addr = 0x81;
uint32_t ruby_txfbase;
uint32_t ruby_tx_csr0_off = 0x0110;
uint32_t ruby_tx_csr1_off = 0x0114;
uint32_t ruby_tx_csr2_off = 0x0118;
uint32_t ruby_tq_csr_off = 0x0510;
uint32_t ruby_tq_sar_off = 0x0514;
uint32_t ruby_tx_done_bit = 1u << 1;
/* 0334b2: RX/TX CSR offsets and per-endpoint RX selection. */
uint32_t ruby_rx_csr0_off = 0x0210;
uint32_t ruby_rx_csr1_off = 0x0214;
uint32_t ruby_rx_csr2_off = 0x0218;
uint32_t ruby_rq_csr_off = 0x0610;
uint32_t ruby_rq_sar_off = 0x0614;
uint32_t ruby_rq_cpr_off = 0x0618;
uint32_t ruby_rq_hiar_off = 0x04c4;
static int ruby_rx_ep_sel = 1;
/* 0304: independent config-order / queue-lifecycle / doorbell axes.
 * Defaults reproduce the 0303 behaviour. */
int ruby_cfg_pre;
static int ruby_qstart_cfg;
int ruby_qstart_keep;
int ruby_txbell_en;
uint32_t ruby_txbell_ms = 1;
uint32_t ruby_tx_eprst_bit = 1u << 17;
uint32_t ruby_txbell_cnt;
uint32_t ruby_txbell_last_ms;
static uint32_t ruby_qstart_cfg_cnt;
int ruby_cfgrst_mode = 0;    /* 0291: default no config EP_RST */
/* 0300: TX ownership is pure QMU DMA.  Only the recovery/injection
 * switches survive from the 0293 audit set. */
int ruby_recover_mask;       /* bit0 in-band, bit1 SENTSTALL, bit2 IRQ */
static int ruby_lpm_fc_en;          /* 0x0860=0 + PM_CTRL bit14/13 */
static int ruby_devrst_pre_en;      /* DEV_SW_RST before port enable */
uint32_t ruby_clr81_reqs;
uint32_t ruby_clr81_hits[4];
uint32_t ruby_resume_vendor_cnt;
uint32_t ruby_recover_suppressed[3];
/* 0298: CLEAR_FEATURE(0x01) parity, QISAR paths. */
int ruby_clr01_en;
uint32_t ruby_clr01_reqs;
uint32_t ruby_clr01_hits;
int ruby_qisar1_w_en = 1;
int ruby_qisar0_isr_en;
/*
 * 0300: software-owned TX queue state.  RESUME is the per-enqueue kick;
 * Q_START is issued only when a prepared GPD exists and the queue has not
 * been started since the last prepare/stop.  The 0x18100 pseudo-active
 * readback is never consulted, so it cannot veto the start any more.
 */
int ruby_tx_queue_started;
uint32_t ruby_qisar0_isr_acks;
volatile uint32_t ruby_ep_ready;
/* 0226: real ACM state — EP0 OUT 7B stored, GET returns stored value */
uint8_t ruby_acm_line_coding[7] = { 0x00, 0xC2, 0x01, 0x00, 0x00, 0x00, 0x08 };
uint16_t ruby_acm_control_state;
uint32_t ruby_acm_line_coding_set;
uint32_t ruby_acm_control_state_set;
/* 0229: ACM-private EP0 slot. State machine is isolated from cmd_line/probe
 * flags; RX service intercepts before cmd_consume/TX drain (early return). */
/* Current live function blob (kept for the multi-interface hole in CL-0221). */
uint8_t ruby_cfg_buf[RUBY_DESC_MAX];
uint32_t ruby_cfg_buf_len;
/*
 * 0197: QMU group on the IRQ service (rubyqmuirq=1, needs rubyusbirq=1).
 * The primary pass only W1Cs the sub-statuses nothing else consumes and
 * routes the rest to their services; every EP2 mutation runs on the
 * service workloop (single owner).  The 1 ms thread keeps two kick-based
 * liveness duties only: the log-pending refill primer and the SENTSTALL
 * watcher (latches with no event path).
 */
int ruby_qmu_irq_mode;
/* 0198: padded frames (rubypad=1): every frame exactly MPS, 24 B header. */
static int ruby_pad_mode;
volatile uint32_t ruby_irq_qmu;
volatile uint32_t ruby_irq_qmu_idle;
volatile uint32_t ruby_irq_qmu_fused;
volatile uint32_t ruby_qmu_push_req;
volatile uint32_t ruby_qmu_rx_req;
volatile uint32_t ruby_qmu_stall_req;
volatile uint32_t ruby_qmu_recover_req;
volatile uint32_t ruby_qmu_rx_recover_req;
volatile uint32_t ruby_qmu_primer_kicks;
volatile uint32_t ruby_qmu_bell_req;
/* 0197 G7: primary-pass occupancy (us), sampled from the C++ wrapper. */
volatile uint32_t ruby_irq_lat_n;
volatile uint32_t ruby_irq_lat_acc_us;
volatile uint32_t ruby_irq_lat_max_us;
void ruby_ep2_config(vm_offset_t mac);

static inline uint32_t
ruby_rd32(vm_offset_t base, uint32_t off)
{
    uint32_t v = *(volatile uint32_t *)(base + off);
    __asm__ volatile("dmb oshld" ::: "memory");
    return v;
}

static inline uint8_t
ruby_rd8(vm_offset_t base, uint32_t off)
{
    return *(volatile uint8_t *)(base + off);
}

static inline void
ruby_wr32(vm_offset_t base, uint32_t off, uint32_t v)
{
    *(volatile uint32_t *)(base + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

static inline void
ruby_wr16(vm_offset_t base, uint32_t off, uint16_t v)
{
    *(volatile uint16_t *)(base + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

extern uint64_t sweet_log_position(void);

void
ruby_seq(const char *ev, uint32_t a, uint32_t b)
{
    printf("RUBY SEQ: t=%u ev=%s a=%08x b=%08x total=%llu\n",
        ruby_ms, ev, a, b,
        (unsigned long long)sweet_log_position());
}

struct ruby_probe_region {
    uint32_t pa;
    uint32_t size;
    vm_offset_t *va;
    const char *name;
    int ro;                     /* 0199: read-only for the probe w32 path */
};

static struct ruby_probe_region ruby_probe_regions[] = {
    { MTU3_PA, MTU3_SIZE, &ruby_mac_base, "mtu3", 0 },
    { IPPC_PA, IPPC_SIZE, &ruby_ippc_base, "ippc", 0 },
    { PHY_PA, PHY_SIZE, &ruby_phy_base, "phy", 0 },
    { GPIO_PA, GPIO_SIZE, &ruby_gpio_base, "gpio", 0 },
    { IFRAO_PA, IFRAO_SIZE, &ruby_ifrao_base, "ifrao", 0 },
    /*
     * 0199: clock audit regions (docs/98 §3a).  Read-only: a stray
     * probe w32 into the PLL or top muxes could glitch the clocks.
     */
    { TOPCKGEN_PA, TOPCKGEN_SIZE, &ruby_topckgen_base, "topckgen", 1 },
    { APMIXED_PA, APMIXED_SIZE, &ruby_apmixed_base, "apmixed", 1 },
};

static struct ruby_probe_region *
ruby_probe_region_for(uint32_t pa, uint32_t len)
{
    uint32_t i;

    if (pa & 3u)
        return NULL;
    for (i = 0; i < sizeof(ruby_probe_regions) /
        sizeof(ruby_probe_regions[0]); i++) {
        struct ruby_probe_region *r = &ruby_probe_regions[i];

        if (r->va == NULL || *r->va == 0)
            continue;
        if (pa < r->pa || len > r->size || pa - r->pa > r->size - len)
            continue;
        return r;
    }
    return NULL;
}

vm_offset_t
ruby_probe_lookup(uint32_t pa, uint32_t len, const char **name)
{
    struct ruby_probe_region *r = ruby_probe_region_for(pa, len);

    if (r == NULL)
        return 0;
    if (name)
        *name = r->name;
    return *r->va + (pa - r->pa);
}

int
ruby_probe_read32(uint32_t pa, uint32_t *out)
{
    vm_offset_t va = ruby_probe_lookup(pa, 4, NULL);

    if (!va)
        return 0;
    *out = ruby_rd32(va, 0);
    return 1;
}

int
ruby_probe_write32(uint32_t pa, uint32_t val)
{
    struct ruby_probe_region *r = ruby_probe_region_for(pa, 4);
    vm_offset_t va;

    if (r == NULL || r->ro)
        return 0;
    va = *r->va + (pa - r->pa);
    ruby_wr32(va, 0, val);
    return 1;
}

void
ruby_trace(uint32_t t, uint16_t type, uint16_t a, uint32_t b, uint32_t c,
    uint32_t d)
{
    (void)t;
    if (ruby_event_count < RUBY_TRACE_MAX) {
        struct ruby_evt *e = &ruby_events[ruby_event_count++];

        e->t = ruby_ms;
        e->type = type;
        e->a = a;
        e->b = b;
        e->c = c;
        e->d = d;
    } else {
        ruby_event_overflow++;
    }
}

void
ruby_snapshot(vm_offset_t mac, vm_offset_t ippc, vm_offset_t gpio, uint32_t t)
{
    ruby_trace(t, RUBY_TR_SNAP, 1, ruby_rd32(ippc, 0x18), 0, 0);
    ruby_trace(t, RUBY_TR_SNAP, 2, ruby_rd32(mac, PM_CTRL - MTU3_PA), 0, 0);
    ruby_trace(t, RUBY_TR_SNAP, 3, ruby_rd32(mac, MISC_CTRL - MTU3_PA), 0, 0);
    ruby_trace(t, RUBY_TR_SNAP, 4, ruby_rd32(mac, USB20_OP - MTU3_PA), 0, 0);
    ruby_trace(t, RUBY_TR_SNAP, 5, ruby_rd32(mac, DEVICE_CONF - MTU3_PA), 0, 0);
    ruby_trace(t, RUBY_TR_SNAP, 6, ruby_rd32(mac, EP0CSR_OFF), 0, 0);
    ruby_trace(t, RUBY_TR_SNAP, 7, ruby_rd32(mac, RXCOUNT0_OFF), 0, 0);
    ruby_trace(t, RUBY_TR_SNAP, 8, ruby_rd32(gpio, GPIO_DIR3), 0, 0);
    ruby_trace(t, RUBY_TR_SNAP, 9, ruby_rd32(gpio, GPIO_DO3), 0, 0);
}

uint32_t ruby_rx_buf_size;
#define RUBY_EP2_MAX_INFLIGHT 16u
#define RUBY_EP2_STUCK_TICKS  2000u     /* ~2 s at 1 ms */
#define RUBY_EP2_IN_IDLE_MS   5000u     /* no host IN this long = not stuck */
#define RUBY_EP2_STUCK_LOG_MS 60000u    /* print at most once a minute */
#define RUBY_LOG_CHUNK  512
#define RUBY_HDR_LEN    16
/*
 * 0143: one log frame per GPD, sized for the 0142 512-byte MPS.  The
 * frame is 16 B header + up to 495 B text = 511 bytes, one below
 * wMaxPacketSize so every GPD still ends on a short packet (the QMU TX
 * done requirement, 0108).  Slots are 512 B apart so no slot crosses a
 * 16 KB page (the mapping check) or a cache-line boundary.
 */
#define RUBY_EP2_FRAME  511
#define RUBY_LOG_TEXT   (RUBY_EP2_FRAME - RUBY_HDR_LEN)
/*
 * 0198: padded frame mode (rubypad=1).  Every frame is exactly MPS so a
 * 16 KB URB aggregates 32 frames; the text length moves into a 24 B
 * header.  0108 saw exact-MPS frames produce no TX done on the 64 B
 * path, so the mode is opt-in and its gates watch the qmu/drain
 * counters directly (docs/98 §4a).
 */
#define RUBY_HDR_LEN_V2 24
#define RUBY_PAD_TEXT   (RUBY_LOG_CHUNK - RUBY_HDR_LEN_V2)
#define RUBY_PAD_MAGIC  0x25u    /* 6-bit format tag, hdr[4] bits 15:10 */

#define RUBY_BULK_FRAMES 32u
#define RUBY_BULK_BYTES  (RUBY_LOG_CHUNK * RUBY_BULK_FRAMES)
/*
 * 0206B: single-GPD isolation.  One 16 KB cached payload per GPD;
 * the QMU slices it into MPS packets.  MAC/PHY/QCR0 stay at 0204b
 * (noise bit set, WTCHRP untouched, checksum enables intact).
 */
uint8_t *ruby_bulk_buf[RUBY_GPD_NUM];
static uint64_t ruby_bulk_pa[RUBY_GPD_NUM];
static void *ruby_bulk_base;
/* 0242: restart counters (declared before their first use in resume). */
uint32_t ruby_ep2_tx_restarts;
uint32_t ruby_ep2_rx_restarts;
/* 0243: watchdog kicks and the ACTIVE readback seen at kick time. */
uint32_t ruby_ep2_tx_kicks;
uint32_t ruby_ep2_active_seen;
static uint32_t ruby_ep2_tx_kick_ms;
/* 0244: same watchdog for the RX queue. */
uint32_t ruby_ep2_rx_kicks;
uint32_t ruby_ep2_rx_active_seen;
static uint32_t ruby_ep2_rx_kick_ms;

/* 0265: read-only TX handoff probes (no behavior change). */
struct ruby_tx_mtr {
    uint32_t t;
    uint16_t ev;
    uint16_t a;
    uint32_t b;
    uint32_t c;
};
static struct ruby_tx_mtr ruby_tx_mtr[RUBY_TX_MTR_SLOTS];
static volatile uint32_t ruby_tx_mtr_idx;
volatile uint32_t ruby_tx_kick_cnt;
volatile uint32_t ruby_tx_kick_src;
volatile uint32_t ruby_tx_kick_ms;
volatile uint32_t ruby_tx_kick_total[4];
uint32_t ruby_bulk_dup_cnt;
uint32_t ruby_bulk_dup_a;
uint32_t ruby_bulk_dup_b;
int ruby_txreset_en;
int ruby_txeprst_en;
int ruby_txsalv_en;        /* 0345: complete-side park salvage */
int ruby_txsoften_en;      /* 0346: demote watchdog misfires */
static int ruby_noise_en;   /* 0272: 0185 noise quirk, default off */
uint32_t ruby_txkick_starts;
uint32_t ruby_txrdy_kicks;   /* 0300: retired, kept for the diag ABI */
int ruby_txreplay_en = 1;    /* 0277: replay preserved TX payloads */
static int ruby_txdone_en = 1;      /* 0279: per-TX-done register snapshot */
static int ruby_lpmhrwe_en = 1;     /* 0283: vendor LPM_HRWE parity */
static int ruby_usb2parity_en = 1;  /* 0285: vendor USB2 init parity */
static int ruby_usbintr_en = 1;     /* 0285: vendor suspend intr parity */
static int ruby_lpmmask_en = 1;     /* 0287: vendor LPM mask / U3 exit parity */
int ruby_txslot = 2;         /* 0288: EP1 IN TX FIFO slot (A/B) */
/* 0309: throughput axes; defaults reproduce the 0308 steady state. */
uint32_t ruby_tx_gpd_len = RUBY_TX_MPS;    /* TX bytes per GPD */
uint32_t ruby_tx_ring_n = RUBY_GPD_NUM;    /* TX GPD slots in use */
uint32_t ruby_rx_ring_n = RUBY_RX_GPD_NUM; /* RX GPD slots in use */
uint32_t ruby_inflight_max = RUBY_EP2_MAX_INFLIGHT;
uint32_t ruby_rx_slot = 2;
static int ruby_txfifo_en = 1;      /* 0289: per-GPD TX FIFO trace */
static uint32_t ruby_txfifo_lines;
uint32_t ruby_flushfifo_cnt;

static void
ruby_txfifo_log(vm_offset_t mac, const char *kind, uint32_t n)
{
    if (!ruby_txfifo_en || ruby_txfifo_lines >= 96)
        return;
    ruby_txfifo_lines++;
    printf("RUBY USB TXFIFO %s n=%u tqcpr=%08x csr0=%08x tqcsr=%08x flush=%u\n",
        kind, n, ruby_rd32(mac, TQCPR1_OFF), ruby_rd32(mac, TX1CSR0_OFF),
        ruby_rd32(mac, TQCSR1_OFF), ruby_flushfifo_cnt);
}
uint8_t ruby_tx_replay_buf[4096];
uint32_t ruby_tx_replay_len;
uint32_t ruby_tx_replay_bytes;
uint32_t ruby_tx_replay_drops;
uint32_t ruby_tx_reset_cnt;
uint32_t ruby_tx_reset_ms;
uint32_t ruby_tx_reset_tries;
uint32_t ruby_tx_progress_deq;
uint32_t ruby_tx_progress_ms;
volatile uint32_t ruby_qmu_txrecover_req;

/* 0255: read-only stall diagnostics. */
volatile uint32_t ruby_qmu_diag_req;
uint32_t ruby_qmu_diag_ms;
static uint32_t ruby_tx_stall_seen;
static uint32_t ruby_tx_resume_logged;
uint32_t ruby_ep2_host_seen;
volatile uint32_t ruby_tx_busy;
uint64_t ruby_log_pos;
uint32_t ruby_push_seq;
uint32_t ruby_push_tries;
uint32_t ruby_stall_seen;
uint32_t ruby_q1_last;
uint32_t ruby_err_last;
uint32_t ruby_recoveries;
uint32_t ruby_ep2_stop_timeouts;
uint32_t ruby_ep2_start_failures;
uint32_t ruby_ep2_recover_skipped;
uint32_t ruby_ep2_stop_spins_last;
uint32_t ruby_ep2_stop_spins_max;
uint32_t ruby_ep2_recover_hold_until;
static uint32_t ruby_ep2_q0_seen;
static uint32_t ruby_ep2_q0_after_kick;
static uint32_t ruby_ep2_drain_freed0;
static uint32_t ruby_ep2_inflight_stuck;
static uint32_t ruby_ep2_last_in_ms;
static uint32_t ruby_ep2_stuck_log_ms;
static uint32_t ruby_ep2_no_log;
uint32_t ruby_ep2_drain_calls;
uint32_t ruby_ep2_drain_salv;
uint32_t ruby_tx_softbell;
uint32_t ruby_tx_softnoop;
uint32_t ruby_ep2_drain_freed_total;
uint32_t ruby_ep2_drain_max;
uint32_t ruby_ep2_drain_noq0;
uint32_t ruby_ep2_cur_bad;
uint32_t ruby_ep2_hwo_gap;
uint32_t ruby_ep2_drain_invariant;
static uint32_t ruby_ep2_drain_bad_last;
uint32_t ruby_ep2_halt_clears;
uint32_t ruby_busy_ticks;
static uint64_t ruby_tx_prod_pos_total;   /* total bytes ever produced */
static uint64_t ruby_tx_prod_pos_prev;    /* pos at last empty strike */
static uint32_t ruby_tx_empty_strikes;    /* # of empty-after-bulk */
static uint32_t ruby_tx_empty_last_ms;    /* ruby_ms at last empty */
uint32_t ruby_txdone_count;

uint32_t ruby_rx_packets;
uint32_t ruby_rx_bytes;
uint32_t ruby_rx_zlp;
uint32_t ruby_rx_last_len;
uint32_t ruby_rx_crc;
uint32_t ruby_rx_errors;
uint32_t ruby_rx_empty;
uint32_t ruby_rx_done_events;
uint32_t ruby_rx_bypasses;
uint32_t ruby_rx_ext_bad;
uint32_t ruby_rx_zlp_err;
uint32_t ruby_rx_stall_seen;
uint32_t ruby_rx_full_laps;   /* 0309: ring-lap wraps */
/* 0260: RX stall diagnostics (read-only snapshot requests). */
uint32_t ruby_rx_last_pkt_ms;
uint32_t ruby_rx_diag_ms;
volatile uint32_t ruby_rx_diag_req;
/* 0299: full-packet choke latch + settle-moment dump request. */
uint32_t ruby_rx_choke_latched;
volatile uint32_t ruby_rx_stall_dump_req;

/* Transitional: sweet log producer used by the log pipe below. */
extern uint32_t sweet_log_copy(uint64_t *pos, char *out, uint32_t max);
extern uint64_t sweet_log_position(void);




/* P9 timeout recovery: nudge the queue, never flush the endpoint FIFO. */
/*
 * 0238: back to the vendor resume semantics.  The 0234 "restart from deq"
 * fallback wrote QMU_Q_START whenever the ACTIVE readback looked 0, which
 * can restart a live queue under the QMU and lose descriptors.
 * 0239: a queue that ran dry never revives with RESUME alone (node
 * restart proved only a full re-program works); re-program the endpoint
 * and START from the oldest unprocessed GPD when ACTIVE stays 0.
 */
void
ruby_tx_mtr_add(uint16_t ev, uint16_t a, uint32_t b, uint32_t c)
{
    uint32_t i = __sync_fetch_and_add(&ruby_tx_mtr_idx, 1) &
        (RUBY_TX_MTR_SLOTS - 1);
    struct ruby_tx_mtr *e = &ruby_tx_mtr[i];

    e->t = ruby_ms;
    e->ev = ev;
    e->a = a;
    e->b = b;
    e->c = c;
}

static void
ruby_tx_mtr_dump(void)
{
    uint32_t i;

    printf("RUBY USB TXMTR idx=%u kicks=%u last_src=%u last_ms=%u "
        "src=%u/%u/%u/%u dup=%u/%u/%u\n",
        ruby_tx_mtr_idx, ruby_tx_kick_cnt, ruby_tx_kick_src,
        ruby_tx_kick_cnt ? (uint32_t)(ruby_ms - ruby_tx_kick_ms) : 0xffffffffu,
        ruby_tx_kick_total[0], ruby_tx_kick_total[1],
        ruby_tx_kick_total[2], ruby_tx_kick_total[3],
        ruby_bulk_dup_cnt, ruby_bulk_dup_a, ruby_bulk_dup_b);
    for (i = 0; i < RUBY_TX_MTR_SLOTS; i++) {
        struct ruby_tx_mtr *e = &ruby_tx_mtr[(ruby_tx_mtr_idx + i) &
            (RUBY_TX_MTR_SLOTS - 1)];

        if (!e->t)
            continue;
        printf("RUBY USB TXM[%02u] t=%u ev=%u a=%u b=%08x c=%08x\n",
            i, e->t, e->ev, e->a, e->b, e->c);
    }
}

/*
 * CLI-0218 hook: lookup EP by its full bEndpointAddress, for the future
 * CL-0219 queue/complete path. Called from push_log/drain replacement
 * (not yet wired into the QMU path).
 */
struct ruby_ep *ruby_ep_for_addr(uint8_t addr) { return ruby_ep_by_addr(addr); }

void
ruby_ep2_config(vm_offset_t mac)
{
    uint32_t i, ok = 1, bad_i = 0;

    ruby_seq("TXCFG_IN", ruby_ep_ready, ruby_cfg_seen);
    if (ruby_ep_ready) {
        ruby_seq("TXCFG_SKIP", ruby_cfg_seen, 0);
        return;
    }
    /*
     * 0146a-qmu: a rearm that could not stop the old QMU (or a host
     * reconfigure) must not reprogram an active queue.
     */
    if (ruby_ep2_qmu_stop(mac) != 0) {
        printf("RUBY USB: EP2 TX stop timeout in config\n");
        return;
    }
    ruby_ep2_host_seen = 0;

    /*
     * 0204b: keep the verified 1 KB ring layout.  The uncached test
     * uses a dedicated, page-aligned allocation; the cached BSS ring
     * remains the fallback.
     */
    if (ruby_dma_uc && !ruby_gpd_ring_alloc && ruby_tx_ep_sel == 1) {
        vm_offset_t va = 0;

        if (kmem_alloc(kernel_map, &va, PAGE_SIZE,
            KMA_DATA | KMA_ZERO | KMA_PERMANENT,
            VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
            printf("RUBY USB: EP2 dma uc alloc failed\n");
            ruby_dma_uc = 0;
        } else {
            ruby_gpd_ring_alloc = (void *)va;
            ruby_ring_pa = ruby_dma_pa(ruby_gpd_ring_alloc);
            if (!ruby_ring_pa ||
                (ruby_ring_pa & (PAGE_SIZE - 1u))) {
                printf("RUBY USB: EP2 dma uc pa bad "
                    "0x%llx\n", ruby_ring_pa);
                kmem_free(kernel_map, va, PAGE_SIZE);
                ruby_gpd_ring_alloc = NULL;
                ruby_ring_pa = 0;
                ruby_dma_uc = 0;
            } else {
                ruby_dc_civac(ruby_gpd_ring_alloc,
                    RUBY_GPD_RING_SZ);
                ruby_dma_mb();
                ruby_gpd_ring_uc = ml_io_map(ruby_ring_pa,
                    PAGE_SIZE);
                if (!ruby_gpd_ring_uc) {
                    printf("RUBY USB: EP2 dma uc map "
                        "failed 0x%llx\n", ruby_ring_pa);
                    kmem_free(kernel_map, va, PAGE_SIZE);
                    ruby_gpd_ring_alloc = NULL;
                    ruby_ring_pa = 0;
                    ruby_dma_uc = 0;
                } else {
                    ruby_gpd_ring_cpu =
                        (uint8_t *)ruby_gpd_ring_uc;
                    ruby_txq_active->clean_cpu =
                        (uint8_t *)ruby_gpd_ring_alloc;
                }
            }
        }
    }
    if (ruby_dma_uc && ruby_gpd_ring_alloc) {
        for (i = 0; i < RUBY_GPD_NUM; i++)
            ruby_gpd_pa[i] =
                ruby_ring_pa + i * RUBY_GPD_STRIDE;
    } else {
        uint8_t *base = ruby_txq_active->ring_cpu;

        ruby_dma_uc = 0;
        ruby_gpd_ring_cpu = base;
        ruby_txq_active->clean_cpu = base;
        ruby_ring_pa = ruby_dma_pa(base);
        if (!ruby_ring_pa || (ruby_ring_pa & 0x3fu) ||
            ((ruby_ring_pa & (PAGE_SIZE - 1u)) +
                RUBY_GPD_RING_SZ > PAGE_SIZE))
            ok = 0;
        for (i = 0; i < RUBY_GPD_NUM; i++) {
            ruby_gpd_pa[i] = ruby_dma_pa(base +
                i * RUBY_GPD_STRIDE);
            if (!ruby_gpd_pa[i] ||
                (ruby_ring_pa &&
                 ruby_gpd_pa[i] != ruby_ring_pa +
                     i * RUBY_GPD_STRIDE)) {
                ok = 0;
                bad_i = i;
            }
        }
    }
    /*
     * 0206B: 64 x 16 KB cached payload buffers, one per ring slot.
     * Payload stays cached; ruby_dc_civac cleans it before every push.
     */
    if (!ruby_bulk_base) {
        vm_offset_t va = 0;

        if (kmem_alloc(kernel_map, &va,
            RUBY_GPD_NUM * RUBY_BULK_BYTES,
            KMA_DATA | KMA_ZERO | KMA_PERMANENT,
            VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
            printf("RUBY USB: EP2 bulk alloc failed\n");
            ok = 0;
        } else {
            ruby_bulk_base = (void *)va;
        }
    }
    if (ruby_bulk_base) {
        for (i = 0; i < RUBY_GPD_NUM; i++) {
            ruby_bulk_buf[i] = (uint8_t *)ruby_bulk_base +
                i * RUBY_BULK_BYTES;
            ruby_bulk_pa[i] = ruby_dma_pa(ruby_bulk_buf[i]);
            if (!ruby_bulk_pa[i] ||
                (ruby_bulk_pa[i] & 0x3fu) ||
                ((ruby_bulk_pa[i] & (PAGE_SIZE - 1u)) +
                    RUBY_BULK_BYTES > PAGE_SIZE)) {
                ok = 0;
                bad_i = i;
            }
        }
    }
    if (!ok) {
        printf("RUBY USB: EP2 map bad i=%u ring=0x%llx bulk=0x%llx "
            "gpd=0x%llx\n", bad_i, ruby_ring_pa, ruby_bulk_pa[bad_i],
            ruby_gpd_pa[bad_i]);
        ruby_ring_pa = 0;
        return;
    }

    {
        uint32_t j;

        ruby_bulk_dup_cnt = 0;
        for (i = 0; i < RUBY_GPD_NUM; i++) {
            for (j = i + 1; j < RUBY_GPD_NUM; j++) {
                if (ruby_bulk_pa[i] && ruby_bulk_pa[i] == ruby_bulk_pa[j]) {
                    ruby_bulk_dup_cnt++;
                    ruby_bulk_dup_a = i;
                    ruby_bulk_dup_b = j;
                    break;
                }
            }
            if (ruby_bulk_dup_cnt)
                break;
        }
        printf("RUBY USB: 0265 bulk pa dup=%u first=%u/%u\n",
            ruby_bulk_dup_cnt, ruby_bulk_dup_a, ruby_bulk_dup_b);
        if (ruby_bulk_dup_cnt)
            ruby_tx_mtr_add(RUBY_MTR_BULK_DUP, (uint16_t)ruby_bulk_dup_a,
                ruby_bulk_dup_b, 0);
    }

    printf("RUBY USB: EP2 ring %s pa=0x%llx cpu=0x%llx "
        "(rubydmauc=%d)\n",
        ruby_dma_uc ? "uncached" : "cached", ruby_ring_pa,
        (unsigned long long)(uintptr_t)ruby_gpd_ring_cpu,
        ruby_dma_uc);

    /*
     * 0131: reset EP2 IN before re-programming it.  EP_RST is the documented
     * way to clear the U2 data toggle / U3 SeqN / flow-control state; the
     * mainline and U-Boot deconfig paths pulse it, and without it a host
     * reset/reconfigure can leave the IN toggle out of sync.
     * 0290: mode 0 skips the pulse (vendor parity), mode 2 pulses before the
     * SET_CONFIGURATION status ACK instead.
     */
    if (ruby_cfgrst_mode == 1)
        ruby_ep2_eprst_tx(mac);
    /* 0188: a re-enumeration re-arms EP2; drop the stale ring state. */
    ruby_ep2_state_reset(mac);

    /*
     * 0142: same 512 MPS on the reset/rearm path.
     * 0300: the QMU owns TX_DMAREQEN; it is set once here and never
     * toggled per packet again.
     */
    ruby_wr32(mac, TX1CSR0_OFF, RUBY_TX_MPS | TX_DMAREQEN);
    /*
     * P9 runs the same bulk endpoint with TX_SLOT(2); 0102 changed this to
     * slot 0 and never restored it.  Bulk type is 0, so only the slot field
     * differs from the verified reference.
     */
    ruby_wr32(mac, TX1CSR1_OFF, (uint32_t)ruby_txslot << 8);
    /*
     * 0258: vendor programs FIFOADDR=0 for EP1 IN (TWRP readback
     * 0x00090000).  P9's 0x200 is a legal mainline slot but not the
     * address this SoC's allocator hands to the first bulk endpoint.
     */
    ruby_wr32(mac, TX1CSR2_OFF, (9u << 16) | ruby_txfbase);
    ruby_seq("TXCFG_CR", ruby_rd32(mac, TX1CSR0_OFF),
        ruby_rd32(mac, TX1CSR2_OFF));

    for (i = 0; i < ruby_tx_ring_n; i++) {
        uint32_t nxt = (i + 1u) % ruby_tx_ring_n;
        uint64_t np = ruby_gpd_pa[nxt];
        uint8_t *g = RUBY_GPD_SLOT(i);

        ruby_gpd_clear(i);
        g[2] = (uint8_t)(((np >> 32) & 0xfu) << 4);
        g[3] = 0;
        *(volatile uint32_t *)(g + 4) = (uint32_t)np;
    }
    if (!ruby_dma_uc)
        ruby_dc_civac(ruby_txq_active->clean_cpu, RUBY_GPD_RING_SZ);
    ruby_dma_mb();

    /*
     * The verified P9 TX path only ever sent short packets.  Keep each
     * frame one byte below wMaxPacketSize so every GPD ends on a short
     * packet; 64-byte frames are an untested exact multiple and never
     * produced a TX done.  Enable the vendor global TX ZLP bit; the
     * GPD ZLP flag stays off, so 511-byte short packets are unchanged.
     */
    /* 0220: TX-done enable BEFORE the queue starts; order mirrors vendor
     * mtu3_qmu (QIESR TX -> global TX-ZLP -> TQERRIESR -> TQHIAR/SAR ->
     * TQCSR START). Starting TQCSR with TX-done unbaked left v6 at STOP
     * (0x08000) and broke prime->drain after a few reads. */
    /*
     * 0236: this used to write TX-done alone, which replaced the probe
     * mask and left only RXQ_EMPTY for RX: the console round showed
     * rxpk=19 with rxdone=3, so GPDs were re-armed far too late and the
     * RX queue stopped.
     * 0237: QIESR0 readback is not reliable; OR-ing it produced an IRQ
     * storm (pass rate jumped ~5x).  Write the fixed enable mask instead.
     */
    ruby_wr32(mac, QIESR0_OFF,
        RUBY_QMU_TX_DONE | QMU_RX_DONE_BIT | QMU_RX_DONE_BIT_EP1);
    ruby_wr32(mac, QCR1_OFF, ruby_rd32(mac, QCR1_OFF) | 0x0006000eu);
    ruby_wr32(mac, TQERRIESR0_OFF,
        ruby_rd32(mac, TQERRIESR0_OFF) | (1u << 17) | (1u << 1));
    ruby_wr32(mac, TQSAR1_OFF, (uint32_t)ruby_ring_pa);
    ruby_wr32(mac, TQHIAR1_OFF, (uint32_t)((ruby_ring_pa >> 32) & 0xfu));
    /* 0300: prepare only; the first prepared GPD performs the Q_START. */
    ruby_tx_queue_started = 0;
    ruby_ep_ready = 1;
    if (ruby_qstart_cfg) {
        /* 0304: vendor mtu3_qmu_start parity -- start the empty ring so the
         * endpoint owns an active queue before the host's first IN. */
        ruby_wr32(mac, TQCSR1_OFF, QMU_Q_START);
        ruby_tx_queue_started = 1;
        ruby_qstart_cfg_cnt++;
        if (ruby_qstart_cfg_cnt <= 8)
            printf("RUBY USB: 0304 qstart_cfg n=%u tq=%08x started=%d\n",
                ruby_qstart_cfg_cnt, ruby_rd32(mac, TQCSR1_OFF),
                ruby_tx_queue_started);
    }
    ruby_seq("TXCFG_OUT", (uint32_t)ruby_ring_pa, ruby_ep_ready);
    printf("RUBY USB: EP2 QMU ring pa=0x%llx gpd[0]=0x%llx gpd[%u]=0x%llx "
        "bulk[0]=0x%llx bulk[%u]=0x%llx frames=%u bytes=%u\n",
        ruby_ring_pa, ruby_gpd_pa[0], (uint32_t)(ruby_tx_ring_n - 1u),
        ruby_gpd_pa[ruby_tx_ring_n - 1], ruby_bulk_pa[0],
        (uint32_t)(ruby_tx_ring_n - 1u), ruby_bulk_pa[ruby_tx_ring_n - 1],
        RUBY_BULK_FRAMES, RUBY_BULK_BYTES);
    /* Fill the queue before the first host IN token; leave one slot free. */
    ruby_ep2_push_log(mac);
}


/*
 * 0231: ACM raw echo ring.  The RX service copies each 0x01 OUT packet here;
 * the TX producer below drains it into GPDs with no log framing, so the host
 * reads back exactly the bytes it wrote.  Producer (RX drain) and consumer
 * (push) run on the same owner: the QMU workloop, or the 1 ms tick when
 * rubyqmuirq=0.
 */
/* 0309: hold one 16 KB host write plus pending data (was 8 KB);
 * ruby_txgpd can reach 16 KB but the old ring dropped the packet. */
#define RUBY_ACM_ECHO_SIZE 32768u
static uint8_t ruby_acm_echo_buf[RUBY_ACM_ECHO_SIZE];
volatile uint32_t ruby_acm_echo_head;
volatile uint32_t ruby_acm_echo_tail;
static uint32_t ruby_acm_echo_bytes;
uint32_t ruby_acm_echo_drops;
uint32_t ruby_acm_echo_dbg_rx;
static uint32_t ruby_acm_echo_dbg_tx;
/* 0240: diagnostics only: how often the 20 ms full-restart fired. */

static uint32_t
ruby_acm_echo_space(void)
{
    return RUBY_ACM_ECHO_SIZE -
        (ruby_acm_echo_head - ruby_acm_echo_tail);
}

void
ruby_acm_echo_enqueue(const uint8_t *data, uint32_t len)
{
    uint32_t off, first;

    if (len == 0)
        return;
    if (len > ruby_acm_echo_space()) {
        ruby_acm_echo_drops += len;
        return;
    }
    off = ruby_acm_echo_head % RUBY_ACM_ECHO_SIZE;
    first = RUBY_ACM_ECHO_SIZE - off;
    if (first > len)
        first = len;
    memcpy(&ruby_acm_echo_buf[off], data, first);
    if (len > first)
        memcpy(&ruby_acm_echo_buf[0], data + first, len - first);
    ruby_acm_echo_bytes += len;
    ruby_dma_wmb();
    ruby_acm_echo_head += len;
}

int
ruby_ep2_data_ready(void)
{
    return ruby_ep_ready && ruby_echo_en;
}

uint32_t
ruby_ep2_data_space(void)
{
    return ruby_acm_echo_space();
}

uint32_t
ruby_ep2_data_enqueue(const uint8_t *data, uint32_t len)
{
    uint32_t space = ruby_acm_echo_space();
    uint32_t n = len < space ? len : space;

    ruby_acm_echo_enqueue(data, n);
    return n;
}

void
ruby_usb_rx_kick(void)
{
    if (ruby_qmu_irq_mode) {
        ruby_qmu_rx_req = 1;
        ruby_usb_irq_kick();
    }
}

/* ECM link notifications must not wait for the next data frame: a host
 * that just opened the data interface is waiting for NETWORK_CONNECTION. */
void
ruby_usb_tx_kick(void)
{
    if (ruby_qmu_irq_mode) {
        ruby_qmu_push_req = 1;
        ruby_usb_irq_kick();
    }
}

static uint32_t
ruby_acm_echo_dequeue(uint8_t *out, uint32_t max)
{
    uint32_t avail = ruby_acm_echo_head - ruby_acm_echo_tail;
    uint32_t off, first, n;

    if (!avail)
        return 0;
    n = avail < max ? avail : max;
    off = ruby_acm_echo_tail % RUBY_ACM_ECHO_SIZE;
    first = RUBY_ACM_ECHO_SIZE - off;
    if (first > n)
        first = n;
    memcpy(out, &ruby_acm_echo_buf[off], first);
    if (n > first)
        memcpy(out + first, &ruby_acm_echo_buf[0], n - first);
    ruby_acm_echo_tail += n;
    return n;
}

/*
 * 0245: forced STOP + full re-program.  RESUME is a no-op while the
 * readback still claims ACTIVE (console: act == kick, inf stuck), so a
 * pseudo-active queue has to be stopped and rebuilt.
 */
/* 0255: read-only stall diagnostic.  No forced stop/restart of any kind. */
void
ruby_ep2_stall_dump(vm_offset_t mac)
{
    uint32_t i, d;

    ruby_tx_stall_seen++;
    printf("RUBY USB TXSTALL alt=%u tq=%08x inf=%u tcsr=%08x "
        "qcr0=%08x qcr1=%08x qcr2=%08x qcr3=%08x tqcpr=%08x rqcpr=%08x "
        "q0=%08x q1=%08x speed=%u tx1csr1=%08x tx1csr2=%08x "
        "rx1csr1=%08x rx1csr2=%08x rq=%08x tkstarts=%u txrdy=%u\n",
        ruby_ecm_alt, ruby_rd32(mac, TQCSR1_OFF), ruby_inflight,
        ruby_rd32(mac, TX1CSR0_OFF), ruby_rd32(mac, QCR0_OFF),
        ruby_rd32(mac, QCR1_OFF), ruby_rd32(mac, QCR2_OFF),
        ruby_rd32(mac, QCR3_OFF), ruby_rd32(mac, TQCPR1_OFF),
        ruby_rd32(mac, RQCPR1_OFF),
        ruby_rd32(mac, QISAR0_OFF), ruby_rd32(mac, QISAR1_OFF),
        ruby_rd32(mac, DEVICE_CONF - MTU3_PA) & 0x7u,
        ruby_rd32(mac, TX1CSR1_OFF), ruby_rd32(mac, TX1CSR2_OFF),
        ruby_rd32(mac, RX1CSR1_OFF), ruby_rd32(mac, RX1CSR2_OFF),
        ruby_rd32(mac, RQCSR1_OFF), ruby_txkick_starts,
        ruby_txrdy_kicks);
    if (!ruby_dma_uc)
        ruby_dc_civac(ruby_txq_active->clean_cpu, RUBY_GPD_RING_SZ);
    d = ruby_gpd_deq;
    for (i = 0; i < 4; i++) {
        uint32_t sl = (d + i) % ruby_tx_ring_n;
        volatile uint8_t *g = RUBY_GPD_SLOT(sl);

        printf("RUBY USB GPD[%02u] f=%02x c=%02x len=%u next=%08x "
            "buf=%08x\n", sl, g[0], g[1],
            (uint32_t)(*(volatile uint16_t *)(g + 12)),
            *(volatile uint32_t *)(g + 4),
            *(volatile uint32_t *)(g + 8));
    }
}

/* A drain after a stall dump proves the host resumed consuming. */
static void
ruby_tx_resume_note(vm_offset_t mac, uint32_t freed)
{
    if (!freed || ruby_tx_stall_seen == ruby_tx_resume_logged)
        return;
    ruby_tx_resume_logged = ruby_tx_stall_seen;
    if (ruby_tx_resume_logged <= 8 || (ruby_tx_resume_logged & 0xfu) == 0)
        printf("RUBY USB TXRESUME n=%u freed=%u inflight=%u tq=%08x alt=%u\n",
            ruby_tx_resume_logged, freed, ruby_inflight,
            ruby_rd32(mac, TQCSR1_OFF), ruby_ecm_alt);
}

void
ruby_ep2_push_log(vm_offset_t mac)
{
    uint32_t q0, q1, txq1, err, enq, i, csr0, fi, frames, tqcsr;
    uint64_t hwo = 0;
    uint64_t pos, np, log_pa;
    uint8_t *g, *buf;
    uint32_t n, queued = 0, freed = 0;
    uint32_t actual_len = 0, acm_zlp = 0, zlp = 0;
    /* 0217: obs-only backpressure counters (see ruby_0x21 diag) */

    if (!ruby_ep_ready || (!ruby_ep2log_on && !ruby_echo_en))
        return;
    ruby_ecm_link_poll(mac);   /* ruby ECM: link-up notification on EP 0x83 */
    if (ruby_ecm_link_step_pending()) {
        ruby_qmu_push_req = 1;   /* second notification in the next pass */
        ruby_usb_irq_kick();
    }
    ruby_push_tries++;

    q0 = ruby_rd32(mac, QISAR0_OFF);
    q1 = ruby_rd32(mac, QISAR1_OFF);
    err = ruby_rd32(mac, TQERRIR0_OFF);
    ruby_q1_last = q1;
    ruby_err_last = err;
    if (q0 & RUBY_QMU_TX_DONE) {
        ruby_wr32(mac, QISAR0_OFF, RUBY_QMU_TX_DONE);
        /* First TX done means the host has issued an IN token. */
        ruby_ep2_host_seen = 1;
        ruby_ep2_last_in_ms = ruby_ms;
        ruby_ep2_q0_seen++;
        ruby_txfifo_log(mac, "done", ruby_ep2_q0_seen);
        /* 0279: per-TX-done register snapshot, bounded (first 16 and every
         * 64th) to compare our inter-packet state with the vendor. */
        if (ruby_txdone_en &&
            (ruby_ep2_q0_seen <= 16 || (ruby_ep2_q0_seen & 0x3fu) == 0))
            printf("RUBY USB TXDONE n=%u tx0=%08x tqcsr=%08x tqcpr=%08x "
                "enq=%u deq=%u inf=%u hwo=%llx q0=%08x q1=%08x\n",
                ruby_ep2_q0_seen, ruby_rd32(mac, TX1CSR0_OFF),
                ruby_rd32(mac, TQCSR1_OFF), ruby_rd32(mac, TQCPR1_OFF),
                ruby_gpd_enq, ruby_gpd_deq, ruby_inflight,
                (unsigned long long)ruby_ep2_hwo_bits(), q0, q1);
        /* 0281: the jam leaves inflight 0, so the stall dump never fires;
         * print the MAC-level registers with the bounded TXDONE snapshot. */
        if (ruby_txdone_en &&
            (ruby_ep2_q0_seen <= 16 || (ruby_ep2_q0_seen & 0x3fu) == 0))
            printf("RUBY USB MAC: devconf=%08x usb3c=%08x pm=%08x "
                "misc=%08x lv1=%08x usb2op=%08x\n",
                ruby_rd32(mac, DEVICE_CONF - MTU3_PA),
                ruby_rd32(mac, USB3_CONFIG - MTU3_PA),
                ruby_rd32(mac, PM_CTRL - MTU3_PA),
                ruby_rd32(mac, MISC_CTRL - MTU3_PA),
                ruby_rd32(mac, LV1IECR - MTU3_PA),
                ruby_rd32(mac, USB20_OP - MTU3_PA));
    }

    freed = 0;
    if (ruby_inflight > 0)
        freed = ruby_ep2_drain(mac, q0);
    if (freed) {
        ruby_busy_ticks = 0;
        ruby_tx_resume_note(mac, freed);
    }

    /*
     * 0213: TXQ_EMPTY fast path. The vendor routes this to the QMU ISR
     * and drains immediately; here we drain right away instead of
     * waiting for the ~2s busy_ticks stall timer below. The snapshot q1
     * was taken at push_log entry, so no new register read is needed.
     */
    if (!freed && ruby_inflight > 0 && ruby_ep2_host_seen &&
        (q1 & QISAR1_TXQ_EMPTY)) {
        freed = ruby_ep2_drain(mac, q0);
        if (freed) {
            ruby_busy_ticks = 0;
            ruby_tx_resume_note(mac, freed);
        }
    }

    if (q0 & RUBY_QMU_TX_DONE) {
        uint32_t cur;

        if (freed == 0 && ruby_inflight > 0) {
            ruby_ep2_drain_freed0++;
            if (ruby_ep2_drain_freed0 <= 3 ||
                (ruby_ep2_drain_freed0 & 0x3f) == 0) {
                cur = ruby_ep2_cur_slot(mac);
                printf("RUBY USB: EP2 drain0 q0=%08x cur=%02x "
                    "enq=%u deq=%u inflight=%u hwo=%llx total=%llu "
                    "pos=%llu seen=%u\n",
                    q0, cur, ruby_gpd_enq, ruby_gpd_deq,
                    ruby_inflight, (unsigned long long)ruby_ep2_hwo_bits(),
                    (unsigned long long)sweet_log_position(),
                    (unsigned long long)ruby_log_pos,
                    ruby_ep2_q0_seen);
            }
        } else if (ruby_ep2_q0_seen <= 3 ||
            (ruby_ep2_q0_seen & 0x3f) == 0) {
            cur = ruby_ep2_cur_slot(mac);
            printf("RUBY USB: EP2 drain q0=%08x cur=%02x enq=%u "
                "deq=%u inflight=%u hwo=%llx freed=%u total=%llu "
                "pos=%llu seen=%u\n",
                q0, cur, ruby_gpd_enq, ruby_gpd_deq, ruby_inflight,
                (unsigned long long)ruby_ep2_hwo_bits(), freed,
                (unsigned long long)sweet_log_position(),
                (unsigned long long)ruby_log_pos, ruby_ep2_q0_seen);
        }
    } else if (freed) {
        if (ruby_ep2_drain_noq0 <= 3 ||
            (ruby_ep2_drain_noq0 & 0xff) == 0)
            printf("RUBY USB: EP2 drain_poll cur=%02x enq=%u deq=%u "
                "inflight=%u hwo=%llx freed=%u calls=%u total=%llu "
                "pos=%llu\n",
                ruby_ep2_cur_slot(mac), ruby_gpd_enq, ruby_gpd_deq,
                ruby_inflight, (unsigned long long)ruby_ep2_hwo_bits(), freed,
                ruby_ep2_drain_calls,
                (unsigned long long)sweet_log_position(),
                (unsigned long long)ruby_log_pos);
    }

    if (ruby_ep2_cur_bad || ruby_ep2_hwo_gap ||
        ruby_ep2_drain_invariant) {
        uint32_t bad = ruby_ep2_cur_bad + ruby_ep2_hwo_gap +
            ruby_ep2_drain_invariant;

        if (bad != ruby_ep2_drain_bad_last) {
            ruby_ep2_drain_bad_last = bad;
            if (bad <= 3 || (bad & 0xff) == 0)
                printf("RUBY USB: EP2 drain_bad q0=%08x cur=%02x "
                    "enq=%u deq=%u inflight=%u hwo=%llx freed=%u "
                    "calls=%u bad=%u gap=%u inv=%u\n",
                    q0, ruby_ep2_cur_slot(mac), ruby_gpd_enq,
                    ruby_gpd_deq, ruby_inflight, (unsigned long long)ruby_ep2_hwo_bits(),
                    freed, ruby_ep2_drain_calls, ruby_ep2_cur_bad,
                    ruby_ep2_hwo_gap, ruby_ep2_drain_invariant);
        }
    }
    /*
     * 0213: QISAR1 is read-update in the vendor and must not be written.
     * Only the TX aggregate bits are observed; the RX poll keeps its own
     * copy of the q1 snapshot taken at push_log entry.
     */
    txq1 = q1 & (QISAR1_TXQ_EMPTY | QISAR1_TXQ_CSERR | QISAR1_TXQ_LENERR);
    if (err || (txq1 & (QISAR1_TXQ_CSERR | QISAR1_TXQ_LENERR))) {
        if (err)
            ruby_wr32(mac, TQERRIR0_OFF, err);
        if (!(ruby_recover_mask & 1))
            ruby_ep2_recover(mac);
        else
            ruby_recover_suppressed[0]++;
    }

    if (ruby_inflight > 0 && freed == 0 && ruby_ep2_host_seen) {
        if (++ruby_busy_ticks > RUBY_EP2_STUCK_TICKS) {
            /*
             * 0146a: a host that stopped issuing IN tokens is idle, not
             * stuck.  The probe path never reads EP2 IN, so the old check
             * printed every 2 s forever and called RESUME on an active
             * queue.  Only diagnose a stuck QMU when the host has issued
             * an IN recently; otherwise re-arm the detector silently.
             */
            if ((uint32_t)(ruby_ms - ruby_ep2_last_in_ms) >
                RUBY_EP2_IN_IDLE_MS) {
                ruby_busy_ticks = 0;
            } else {
                freed = ruby_ep2_drain(mac, q0);
                if (freed) {
                    ruby_busy_ticks = 0;
                } else {
                    ruby_ep2_inflight_stuck++;
                    if (ruby_ep2_inflight_stuck == 1 ||
                        (uint32_t)(ruby_ms - ruby_ep2_stuck_log_ms) >=
                            RUBY_EP2_STUCK_LOG_MS) {
                        printf("RUBY USB: EP2 stuck q0=%08x cur=%02x enq=%u "
                            "deq=%u inflight=%u hwo=%llx total=%llu pos=%llu "
                            "events=%u\n",
                            q0, ruby_ep2_cur_slot(mac), ruby_gpd_enq,
                            ruby_gpd_deq, ruby_inflight,
                            (unsigned long long)ruby_ep2_hwo_bits(),
                            (unsigned long long)sweet_log_position(),
                            (unsigned long long)ruby_log_pos,
                            ruby_ep2_inflight_stuck);
                        printf("RUBY USB: EP2 stuck2 drain=%u noq0=%u bad=%u "
                            "gap=%u inv=%u max=%u calls=%u\n",
                            ruby_ep2_drain_freed_total,
                            ruby_ep2_drain_noq0, ruby_ep2_cur_bad,
                            ruby_ep2_hwo_gap, ruby_ep2_drain_invariant,
                            ruby_ep2_drain_max, ruby_ep2_drain_calls);
                        ruby_ep2_stuck_log_ms = ruby_ms;
                        ruby_tx_mtr_add(RUBY_MTR_TX_STALL,
                            (uint16_t)ruby_inflight,
                            ruby_rd32(mac, TX1CSR0_OFF),
                            ruby_rd32(mac, TQCSR1_OFF));
                        printf("RUBY USB TXPROBE tqcsr=%08x tqcpr=%08x "
                            "tqhiar=%08x tx0=%08x inf=%u enq=%u deq=%u "
                            "hwo=%llx q0=%08x q1=%08x kicks=%u src=%u\n",
                            ruby_rd32(mac, TQCSR1_OFF),
                            ruby_rd32(mac, TQCPR1_OFF),
                            ruby_rd32(mac, TQHIAR1_OFF),
                            ruby_rd32(mac, TX1CSR0_OFF), ruby_inflight,
                            ruby_gpd_enq, ruby_gpd_deq,
                            (unsigned long long)ruby_ep2_hwo_bits(),
                            ruby_rd32(mac, QISAR0_OFF),
                            ruby_rd32(mac, QISAR1_OFF),
                            ruby_tx_kick_cnt, ruby_tx_kick_src);
                        ruby_tx_mtr_dump();
                    }
                    if (ruby_ep2_inflight_stuck == 1)
                        ruby_ep2_dump_gpd(mac, 20, 32);
                    ruby_ep2_resume(mac);
                }
            }
        }
    } else if (ruby_inflight == 0 || !ruby_ep2_host_seen) {
        ruby_busy_ticks = 0;
    }

    /*
     * Keep at least one GPD free so the QMU always has a slot it can stop
     * on instead of wrapping into a completed-but-not-drained GPD.  The
     * vendor ring reserves one GPD for the same reason.
     */
    if (!ruby_dma_uc)
        ruby_dc_civac(ruby_txq_active->clean_cpu, RUBY_GPD_RING_SZ);
    for (i = 0; i < ruby_tx_ring_n; i++)
        if (RUBY_GPD_SLOT(i)[0] & 1u)
            hwo |= 1ull << i;

    if (ruby_inflight == 0 && ruby_log_pos != 0 &&
        ruby_log_pos == ruby_tx_prod_pos_prev) {
        ruby_tx_prod_pos_prev = 0;
    } else if (ruby_inflight == 0 && ruby_log_pos != 0) {
        ruby_tx_prod_pos_prev = ruby_log_pos;
        ruby_tx_empty_strikes++;
        ruby_tx_empty_last_ms = ruby_ms;
    }
    while (ruby_inflight < ruby_inflight_max) {
        enq = ruby_gpd_enq;
        g = RUBY_GPD_SLOT(enq);
        if (hwo & (1ull << enq))
            break;              /* safety net: never rewrite an owned slot */

        buf = ruby_bulk_buf[enq];
        log_pa = ruby_bulk_pa[enq];
        pos = ruby_log_pos;
        frames = 0;
        csr0 = ruby_rd32(mac, TX1CSR0_OFF);
        if (csr0 & (1u << 22))  /* TX_SENTSTALL is W1C */
            ruby_wr32(mac, TX1CSR0_OFF,
                (csr0 & ~(1u << 22)) | (1u << 22));
        tqcsr = ruby_rd32(mac, TQCSR1_OFF);
        acm_zlp = 0;
        if (ruby_echo_en) {
            /* 0231: raw echo bytes, no log frame header or padding. */
            if (ruby_tx_replay_len > 0) {
                /* 0277: re-send payloads preserved across a TX rebuild. */
                n = ruby_tx_replay_len;
                if (n > ruby_tx_gpd_len)
                    n = ruby_tx_gpd_len;
                memcpy(buf, ruby_tx_replay_buf, n);
                memmove(ruby_tx_replay_buf, ruby_tx_replay_buf + n,
                    ruby_tx_replay_len - n);
                ruby_tx_replay_len -= n;
                ruby_tx_replay_bytes += n;
                if (ruby_acm_echo_dbg_tx < 12) {
                    ruby_acm_echo_dbg_tx++;
                    printf("RUBY USB ACM TXREP n=%u left=%u bytes=%u\n",
                        n, ruby_tx_replay_len, ruby_tx_replay_bytes);
                }
                acm_zlp = (ruby_zlp_en && n == ruby_tx_gpd_len &&
                    ruby_tx_replay_len == 0) ? 1u : 0u;
                actual_len = n;
                frames = 1;
            } else {
            /*
             * 0300: echo one host read as a chain of <=MPS GPDs.
             * 0309: the chunk cap is ruby_txgpd (default 512 = MPS).
             * The ring budget bounds a single push pass; the remainder
             * stays queued for the next pass.
             */
            if (ruby_ecm_enabled()) {
                /* ruby ECM: one frame per transfer, never crossing a frame
                 * boundary; frames end on a short packet (no ZLP). */
                n = ruby_ecm_tx_dequeue(buf, ruby_tx_gpd_len);
                if (!n)
                    break;
                acm_zlp = 0;
            } else {
            n = ruby_acm_echo_dequeue(buf, ruby_tx_gpd_len);
            if (!n)
                break;
            /* The transfer ends exactly on an MPS boundary only when the
             * dequeue also drained the ring; then this chunk carries ZLP. */
            acm_zlp = (ruby_zlp_en && n == ruby_tx_gpd_len &&
                ruby_acm_echo_head == ruby_acm_echo_tail) ? 1u : 0u;
            }
            if (ruby_acm_echo_dbg_tx < 8) {
                ruby_acm_echo_dbg_tx++;
                printf("RUBY USB ACM TX n=%u enq=%u inflight=%u zlp=%u\n",
                    n, enq, ruby_inflight, acm_zlp);
            }
            actual_len = n;
            frames = 1;
            }
        } else {
            for (fi = 0; fi < RUBY_BULK_FRAMES; fi++) {
                uint8_t *fbuf = buf + fi * RUBY_LOG_CHUNK;
                uint32_t *fhdr = (uint32_t *)fbuf;

                n = sweet_log_copy(&pos,
                    (char *)fbuf + RUBY_HDR_LEN_V2, RUBY_PAD_TEXT);
                if (!n)
                    break;
                fhdr[0] = (ruby_push_seq & 0xffffu) |
                    ((enq & 0x3fu) << 16) |
                    ((ruby_popcount64(hwo) & 0x3fu) << 22) |
                    ((ruby_stall_seen & 0xfu) << 28);
                fhdr[1] = (q0 & 0xffu) | ((q1 & 0xffu) << 8) |
                    ((tqcsr & 0xffffu) << 16);
                fhdr[2] = err;
                fhdr[3] = csr0;
                fhdr[4] = (uint32_t)n | (RUBY_PAD_MAGIC << 10);
                fhdr[5] = 0;
                memset(fbuf + RUBY_HDR_LEN_V2 + n, 0,
                    (size_t)(RUBY_PAD_TEXT - n));
                ruby_push_seq++;
                frames++;
                actual_len += (RUBY_HDR_LEN_V2 + n);
            }
            if (!frames) {
                ruby_ep2_no_log++;
                if (ruby_ep2_no_log <= 3 ||
                    (ruby_ep2_no_log & 0x3f) == 0)
                    printf("RUBY USB: EP2 no_log n=%u enq=%u deq=%u "
                        "inflight=%u total=%llu pos=%llu\n",
                        ruby_ep2_no_log, ruby_gpd_enq, ruby_gpd_deq,
                        ruby_inflight,
                        (unsigned long long)sweet_log_position(),
                        (unsigned long long)ruby_log_pos);
                break;
            }
        }

        np = ruby_gpd_pa[(enq + 1u) % ruby_tx_ring_n];
        /* 0214: vendor prepare_tx_gpd step 4 - clear next slot's HWO
         * before publishing current. QMU follows next_gpd; at the
         * enq=n-1 seam a stale HWO=1 on slot 0 would corrupt the walk.
         * ruby_gpd_clear zeros the full 16B descriptor. */
        ruby_gpd_clear((enq + 1u) % ruby_tx_ring_n);
        ruby_gpd_clear(enq);
        g[0] = 1u << 7;
        g[2] = (uint8_t)(((log_pa >> 32) & 0xfu) |
            (((np >> 32) & 0xfu) << 4));
        *(volatile uint32_t *)(g + 4) = (uint32_t)np;
        *(volatile uint32_t *)(g + 8) = (uint32_t)log_pa;
        /* 0215: variable length + ZLP tail flag on 512-multiples.
         * qcr1 TX_ZLP is already on (0211 L1981); the tail ZLP needs the
         * GPD flag itself. dw3 low 12 bits = byte count, BIT(29) mirrors
         * vendor GPD_EXT_FLAG_ZLP for the ext flag (old IP path). */
        /*
         * 0300: the ZLP tail belongs to the last chunk of a transfer whose
         * total is an exact 512 multiple (acm_zlp, computed at dequeue).
         * The non-ACM log path keeps the per-frame 512 rule.
         */
        if (ruby_echo_en)
            zlp = acm_zlp;
        else
            zlp = ((actual_len % RUBY_LOG_CHUNK) == 0) ? 1u : 0u;
        *(volatile uint32_t *)(g + 12) =
            (actual_len) | (zlp ? (1u << 29) : 0);
        /* 0252: TX uses the vendor's zero checksum byte (its CS engine is
         * off); RX keeps a computed checksum. */
        g[1] = 0;
        /* Payload is cached; clean exactly the bytes this GPD exposes. */
        ruby_dc_civac(buf, ruby_echo_en ?
            ((actual_len + 63u) & ~63u) : RUBY_BULK_BYTES);
        if (!ruby_dma_uc) {
            ruby_dc_civac(g, RUBY_GPD_DESC);
            ruby_dma_wmb();         /* fields before HWO */
        } else {
            ruby_dma_mb();          /* uncached writes complete */
        }
        g[0] = (1u << 0) | (1u << 7);
        if (!ruby_dma_uc) {
            ruby_dc_civac(g, RUBY_GPD_DESC); /* publish HWO */
            /* 0263: the QMU reads the next GPD right after this one; make
             * its cleared state visible too (U-Boot 044d7003a7). */
            ruby_dc_civac(RUBY_GPD_SLOT((enq + 1u) % ruby_tx_ring_n),
                RUBY_GPD_DESC);
        }
        /* 0221: 1:1 req:GPD binding. One ruby_req owns this slot; queue
         * under ep lock, completed by ruby_ep2_drain -> ruby_ep_complete. */
        ruby_txfifo_log(mac, "enq", enq);
        {
            struct ruby_ep *txep = ruby_ep_for_addr(ruby_tx_ep_addr);
            struct ruby_req *rq = &ruby_xfer_reqs[enq];
            rq->buf = buf; rq->len = actual_len; rq->done = NULL; rq->ctx = NULL;
            if (txep)
                ruby_ep_queue(txep, rq);
        }
        ruby_tx_prod_pos_total += actual_len;
        ruby_log_pos = pos;
        ruby_gpd_enq = (enq + 1u) % ruby_tx_ring_n;
        ruby_inflight++;
        /*
         * 0305: the watchdog grace runs from the packet's enqueue.
         * progress_ms is otherwise only set at drain and is still 0 after
         * boot, so the first prepared packet was rebuilt (FIFO flushed) on
         * the next tick.
         */
        ruby_tx_progress_ms = ruby_ms;
        hwo |= 1ull << enq;
        queued++;
        ruby_tx_mtr_add(RUBY_MTR_TX_PUSH, (uint16_t)enq,
            actual_len, (uint32_t)log_pa);
    }

    ruby_tx_busy = (ruby_inflight > 0) ? 1u : 0u;
    if (!queued) {
        /*
         * 0241: with no fresh data this pass used to return before the
         * doorbell, so a stalled queue was never retried (console: inf=9,
         * tq=0).  Keep nudging/restarting while descriptors are pending.
         * 0255: vendor semantics only -- no resume/restart on the idle
         * path; new GPDs ring the doorbell from the enqueue path.
         */
        return;
    }

    /*
     * Do not clear QISAR0 here.  The vendor clears the TX done bit only
     * after qmu_done_isr() has consumed it; clearing it after a kick can
     * drop a completion that arrives before the next push_log().
     */
    ruby_dma_mb();              /* descriptor clean complete before doorbell */
    ruby_tx_kick_cnt++;
    ruby_tx_kick_src = RUBY_TX_SRC_PUSH;
    ruby_tx_kick_ms = ruby_ms;
    ruby_tx_kick_total[RUBY_TX_SRC_PUSH]++;
    {
        uint32_t tq = ruby_rd32(mac, TQCSR1_OFF);

        ruby_tx_mtr_add(RUBY_MTR_TX_KICK, RUBY_TX_SRC_PUSH,
            tq, ruby_inflight);
        /*
         * 0300: first prepared GPD since prepare/stop/clear.  START from
         * the oldest pending GPD.  The decision is software-owned, so the
         * 0x18100 pseudo-active readback can neither veto nor fake it.
         * 0309: also restart when the queue stopped after draining; RESUME
         * on a stopped queue is a no-op and stranded the tail of a burst.
         */
        if (!ruby_tx_queue_started || !(tq & QMU_Q_ACTIVE)) {
            uint64_t kpa = ruby_gpd_pa[ruby_gpd_deq % ruby_tx_ring_n];

            ruby_wr32(mac, TQSAR1_OFF, (uint32_t)kpa);
            ruby_wr32(mac, TQHIAR1_OFF, (uint32_t)((kpa >> 32) & 0xfu));
            ruby_wr32(mac, TQCSR1_OFF, QMU_Q_START);
            ruby_tx_queue_started = 1;
            ruby_txkick_starts++;
        } else {
            /* Vendor mtu3_qmu_resume kick: RESUME only. */
            ruby_wr32(mac, TQCSR1_OFF, QMU_Q_RESUME);
        }
    }

    if (ruby_rd32(mac, QISAR0_OFF) & RUBY_QMU_TX_DONE) {
        ruby_ep2_q0_after_kick++;
        if (ruby_ep2_q0_after_kick <= 3 ||
            (ruby_ep2_q0_after_kick & 0x3f) == 0)
            printf("RUBY USB: EP2 q0_after_kick n=%u enq=%u deq=%u "
                "inflight=%u total=%llu pos=%llu\n",
                ruby_ep2_q0_after_kick, ruby_gpd_enq, ruby_gpd_deq,
                ruby_inflight,
                (unsigned long long)sweet_log_position(),
                (unsigned long long)ruby_log_pos);
    }
}

void
ruby_ep2_status_poll(vm_offset_t mac)
{
    uint32_t csr;

    if (!ruby_ep_ready)
        return;
    csr = ruby_rd32(mac, TX1CSR0_OFF);
    if (csr & TX_SENTSTALL) {
        ruby_stall_seen++;
        printf("RUBY USB: EP2 stall tx0=%08x q0=%08x q1=%08x "
            "err=%08x tqcsr=%08x cur=%02x enq=%u deq=%u "
            "inflight=%u hwo=%llx total=%llu pos=%llu\n",
            csr, ruby_rd32(mac, QISAR0_OFF),
            ruby_rd32(mac, QISAR1_OFF),
            ruby_rd32(mac, TQERRIR0_OFF),
            ruby_rd32(mac, TQCSR1_OFF), ruby_ep2_cur_slot(mac),
            ruby_gpd_enq, ruby_gpd_deq, ruby_inflight,
            (unsigned long long)ruby_ep2_hwo_bits(),
            (unsigned long long)sweet_log_position(),
            (unsigned long long)ruby_log_pos);
        printf("RUBY USB: EP2 stall2 drain=%u noq0=%u bad=%u "
            "gap=%u inv=%u max=%u calls=%u\n",
            ruby_ep2_drain_freed_total, ruby_ep2_drain_noq0,
            ruby_ep2_cur_bad, ruby_ep2_hwo_gap,
            ruby_ep2_drain_invariant, ruby_ep2_drain_max,
            ruby_ep2_drain_calls);
        if (!(ruby_recover_mask & 2))
            ruby_ep2_recover(mac);
        else
            ruby_recover_suppressed[1]++;
    }
}

static int
ruby_cmd_streq(const char *a, const char *b)
{
    while (*a && *a == *b) {
        a++;
        b++;
    }
    return (*a == '\0' && *b == '\0');
}

static int
ruby_cmd_prefix(const char *a, const char *b)
{
    while (*b) {
        if (*a++ != *b++)
            return 0;
    }
    return 1;
}

static const char *
ruby_skip_spaces(const char *s)
{
    while (*s == ' ' || *s == '\t')
        s++;
    return s;
}

static int
ruby_parse_u32(const char **sp, uint32_t *out)
{
    const char *s = ruby_skip_spaces(*sp);
    uint64_t v = 0;
    uint32_t base = 10, digits = 0;

    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
        base = 16;
        s += 2;
    }
    for (;;) {
        uint32_t d;

        if (*s >= '0' && *s <= '9')
            d = (uint32_t)(*s - '0');
        else if (base == 16 && *s >= 'a' && *s <= 'f')
            d = (uint32_t)(*s - 'a' + 10);
        else if (base == 16 && *s >= 'A' && *s <= 'F')
            d = (uint32_t)(*s - 'A' + 10);
        else
            break;
        if (v > 0xffffffffull / base)
            return 0;
        v = v * base + d;
        if (v > 0xffffffffull)
            return 0;
        digits++;
        s++;
    }
    if (!digits)
        return 0;
    *sp = s;
    *out = (uint32_t)v;
    return 1;
}

static void
ruby_cmd_r32(uint32_t pa)
{
    uint32_t v;

    if (!ruby_probe_read32(pa, &v)) {
        printf("RUBY CMD: err: unmapped %08x\n", pa);
        return;
    }
    printf("RUBY CMD: r32[%08x]=%08x\n", pa, v);
}

static void
ruby_cmd_w32(uint32_t pa, uint32_t val)
{
    uint32_t rb;

    if (!ruby_probe_enabled) {
        printf("RUBY CMD: err: probe locked\n");
        return;
    }
    if (!ruby_probe_write32(pa, val)) {
        printf("RUBY CMD: err: unmapped %08x\n", pa);
        return;
    }
    (void)ruby_probe_read32(pa, &rb);
    ruby_seq("PROBE_W32", pa, val);
    printf("RUBY CMD: w32[%08x]=%08x -> %08x\n", pa, val, rb);
}

static void
ruby_cmd_dump(uint32_t pa, uint32_t count)
{
    const char *name = NULL;
    uint32_t i;

    if (count == 0 || count > 64) {
        printf("RUBY CMD: err: dump count 1..64\n");
        return;
    }
    if (!ruby_probe_lookup(pa, count * 4u, &name)) {
        printf("RUBY CMD: err: unmapped %08x+%u\n", pa, count * 4u);
        return;
    }
    printf("RUBY CMD: dump %s\n", name ? name : "?");
    for (i = 0; i < count; i += 4) {
        uint32_t v0 = 0, v1 = 0, v2 = 0, v3 = 0;
        (void)ruby_probe_read32(pa + (i + 0u) * 4u, &v0);
        if (i + 1u < count)
            (void)ruby_probe_read32(pa + (i + 1u) * 4u, &v1);
        if (i + 2u < count)
            (void)ruby_probe_read32(pa + (i + 2u) * 4u, &v2);
        if (i + 3u < count)
            (void)ruby_probe_read32(pa + (i + 3u) * 4u, &v3);
        printf("RUBY CMD: dump[%08x] %08x %08x %08x %08x\n",
            pa + i * 4u, v0, v1, v2, v3);
    }
}

static void
ruby_cmd_ring(vm_offset_t mac)
{
    uint32_t rx_hwo = 0, i;

    if (!ruby_rx_uc)
        ruby_dc_civac(ruby_rx_gpd_ring_cpu, RUBY_RX_GPD_RING_SZ);
    for (i = 0; i < ruby_rx_ring_n; i++)
        if (ruby_rx_gpd_ring_cpu[i * 16] & 1u)
            rx_hwo |= 1u << i;
    printf("RUBY CMD: ring tx cur=%02x enq=%u deq=%u inflight=%u "
        "hwo=%llx\n", ruby_ep2_cur_slot(mac), ruby_gpd_enq, ruby_gpd_deq,
        ruby_inflight, (unsigned long long)ruby_ep2_hwo_bits());
    printf("RUBY CMD: ring rx cur=%02x deq=%u hwo=%x\n",
        ruby_ep2_rx_cur_slot(mac), ruby_rx_deq, rx_hwo);
}

static void
ruby_func_probe_dispatch(vm_offset_t mac, char *line)
{
    const char *text;

    while (*line == ' ' || *line == '\t')
        line++;
    if (!*line)
        return;
    if (ruby_ep_test_cmd(mac, line))
        return;
    if (ruby_probe_cmd(line))
        return;
    if (ruby_cmd_streq(line, "help")) {
        printf("RUBY CMD: help stat ring echo ep1 ep1detach "
            "ep1tty ep1raw r32 w32 dump <text>\n");
        return;
    }
    if (ruby_cmd_prefix(line, "r32 ")) {
        const char *p = line + 4;
        uint32_t pa;

        if (ruby_parse_u32(&p, &pa) && *ruby_skip_spaces(p) == '\0')
            ruby_cmd_r32(pa);
        else
            printf("RUBY CMD: err: r32 <addr>\n");
        return;
    }
    if (ruby_cmd_prefix(line, "w32 ")) {
        const char *p = line + 4;
        uint32_t pa, val;

        if (ruby_parse_u32(&p, &pa) && ruby_parse_u32(&p, &val) &&
            *ruby_skip_spaces(p) == '\0')
            ruby_cmd_w32(pa, val);
        else
            printf("RUBY CMD: err: w32 <addr> <val>\n");
        return;
    }
    if (ruby_cmd_prefix(line, "dump ")) {
        const char *p = line + 5;
        uint32_t pa, count;

        if (ruby_parse_u32(&p, &pa) && ruby_parse_u32(&p, &count) &&
            *ruby_skip_spaces(p) == '\0')
            ruby_cmd_dump(pa, count);
        else
            printf("RUBY CMD: err: dump <addr> <count>\n");
        return;
    }
    if (ruby_cmd_streq(line, "stat")) {
        printf("RUBY CMD: stat push=%u seq=%u q0=%08x q1=%08x "
            "err=%08x tqcsr=%08x tx0=%08x rec=%u clears=%u\n",
            ruby_push_tries, ruby_push_seq,
            ruby_rd32(mac, QISAR0_OFF), ruby_rd32(mac, QISAR1_OFF),
            ruby_rd32(mac, TQERRIR0_OFF), ruby_rd32(mac, TQCSR1_OFF),
            ruby_rd32(mac, TX1CSR0_OFF), ruby_recoveries,
            ruby_ep2_halt_clears);
        printf("RUBY CMD: stat rx pkts=%u bytes=%u last=%u err=%u "
            "zlp=%u ext_bad=%u cmds=%u cmd_err=%u\n",
            ruby_rx_packets, ruby_rx_bytes, ruby_rx_last_len,
            ruby_rx_errors, ruby_rx_zlp, ruby_rx_ext_bad,
            ruby_cmd_count, ruby_cmd_errors);
        printf("RUBY CMD: stat drain=%u noq0=%u bad=%u gap=%u inv=%u "
            "max=%u txdone=%u\n",
            ruby_ep2_drain_freed_total, ruby_ep2_drain_noq0,
            ruby_ep2_cur_bad, ruby_ep2_hwo_gap,
            ruby_ep2_drain_invariant, ruby_ep2_drain_max,
            ruby_txdone_count);
        return;
    }
    if (ruby_cmd_streq(line, "ring")) {
        ruby_cmd_ring(mac);
        return;
    }
    if (ruby_cmd_streq(line, "echo")) {
        printf("RUBY CMD: echo:\n");
        return;
    }
    if (ruby_cmd_prefix(line, "echo ")) {
        text = line + 5;
        while (*text == ' ' || *text == '\t')
            text++;
        printf("RUBY CMD: echo: %s\n", text);
        return;
    }
    if (ruby_cmd_streq(line, "ep1")) {
        ruby_usb_io_status();
        return;
    }
    if (ruby_cmd_streq(line, "ep1detach")) {
        ruby_usb_io_force_echo();
        printf("RUBY CMD: ep1 force-detach\n");
        ruby_usb_io_status();
        return;
    }
    if (ruby_cmd_streq(line, "ep1tty")) {
        ruby_usb_io_force_owner(ruby_usb_io_tty_open() ?
            RUBY_USB_IO_TTY : RUBY_USB_IO_ECHO);
        printf("RUBY CMD: ep1 force-tty\n");
        ruby_usb_io_status();
        return;
    }
    if (ruby_cmd_streq(line, "en0up")) {
        ruby_ecm_ioeth_en0up();
        ruby_ecm_status();
        return;
    }
    if (ruby_cmd_streq(line, "ep1raw")) {
        ruby_usb_io_force_owner(RUBY_USB_IO_RAW);
        printf("RUBY CMD: ep1 force-raw\n");
        ruby_usb_io_status();
        return;
    }
    printf("RUBY CMD: err: %s\n", line);
}

void
ruby_cmd_submit(uint32_t seq, const char *line)
{
    uint32_t i;

    if (ruby_cmd_busy || ruby_cmd_pending) {
        ruby_cmd_busy_rejects++;
        printf("RUBY CMD[%u]: busy\n", seq);
        return;
    }
    for (i = 0; i < RUBY_CMD_MAX && line[i]; i++)
        ruby_cmd_line[i] = line[i];
    ruby_cmd_line[i] = '\0';
    ruby_cmd_seq_pending = seq;
    ruby_cmd_pending = 1;
}

void
ruby_cmd_tick(vm_offset_t mac)
{
    uint32_t seq;

    if (!ruby_cmd_pending || ruby_cmd_busy)
        return;
    ruby_cmd_busy = 1;
    ruby_cmd_pending = 0;
    seq = ruby_cmd_seq_pending;
    ruby_cmd_seq_active = seq;
    ruby_cmd_count++;
    ruby_func_probe_dispatch(mac, ruby_cmd_line);
    printf("RUBY CMD[%u]: done\n", seq);
    ruby_cmd_seq_active = 0;
    ruby_cmd_busy = 0;
    ruby_cmd_done++;
}

void
ruby_cmd_consume(vm_offset_t mac, const uint8_t *data, uint32_t len)
{
    uint32_t i;

    for (i = 0; i < len; i++) {
        uint8_t c = data[i];

        if (c == '\r' || c == '\n') {
            if (ruby_cmd_len) {
                ruby_cmd_buf[ruby_cmd_len] = '\0';
                ruby_func_probe_dispatch(mac, ruby_cmd_buf);
                ruby_cmd_count++;
                ruby_cmd_len = 0;
            }
            continue;
        }
        if (c == 0)
            continue;
        if (ruby_cmd_len + 1u >= sizeof(ruby_cmd_buf)) {
            ruby_cmd_errors++;
            printf("RUBY CMD: err: overflow\n");
            ruby_cmd_len = 0;
            continue;
        }
        ruby_cmd_buf[ruby_cmd_len++] = (char)c;
    }
}

/* ---- handoff dump (rubydump=1), aligned with the P9 probe order ---- */
static int
ruby_dump_on(void)
{
    /* 0348: retired knob, was rubydump (never set on any verified boot). */
    return 0;
}

static void
ruby_dump_regs(uint32_t stage, vm_offset_t ippc, vm_offset_t mac,
    vm_offset_t phy)
{
    printf("RUBY DUMP stage=%u IPPC c0=%08x c1=%08x c2=%08x c3=%08x\n",
        stage, ruby_rd32(ippc, 0x00), ruby_rd32(ippc, 0x04),
        ruby_rd32(ippc, 0x08), ruby_rd32(ippc, 0x0c));
    printf("RUBY DUMP stage=%u IPPC sts1=%08x sts2=%08x otg=%08x dev=%08x ver=%08x\n",
        stage, ruby_rd32(ippc, 0x10), ruby_rd32(ippc, 0x14),
        ruby_rd32(ippc, 0x18), ruby_rd32(ippc, 0x28),
        ruby_rd32(ippc, 0xa4));
    printf("RUBY DUMP stage=%u MAC pm=%08x misc=%08x op=%08x devconf=%08x ep0=%08x\n",
        stage, ruby_rd32(mac, PM_CTRL - MTU3_PA),
        ruby_rd32(mac, MISC_CTRL - MTU3_PA),
        ruby_rd32(mac, USB20_OP - MTU3_PA),
        ruby_rd32(mac, DEVICE_CONF - MTU3_PA),
        ruby_rd32(mac, EP0CSR_OFF));
    if (phy) {
        printf("RUBY DUMP stage=%u PHY dtm0=%08x dtm1=%08x acr3=%08x acr4=%08x acr5=%08x acr6=%08x\n",
            stage, ruby_rd32(phy, PHY_U2_DTM0),
            ruby_rd32(phy, PHY_U2_DTM1), ruby_rd32(phy, PHY_U2_ACR3),
            ruby_rd32(phy, PHY_U2_ACR4), ruby_rd32(phy, PHY_U2_ACR5),
            ruby_rd32(phy, PHY_U2_ACR6));
        printf("RUBY DUMP stage=%u U3 phya1=%08x chipd=%08x dmon1=%08x\n",
            stage, ruby_rd32(phy, PHY_U3_PHYA),
            ruby_rd32(phy, PHY_U3_CHIP), ruby_rd32(phy, PHY_U2_DMON1));
    }
}

static void
ruby_dump_dt(void)
{
    const uint8_t *dt = (const uint8_t *)PE_state.deviceTreeHead;
    vm_size_t size = PE_state.deviceTreeSize;
    uint8_t hdr[64];
    vm_size_t i;

    printf("RUBY DUMP stage=0 DT head=%p size=0x%x bootargs=%p\n",
        PE_state.deviceTreeHead, (unsigned)size, PE_state.bootArgs);
    if (!dt || size < 16)
        return;
    /* Only dereference a kernel VA; never a raw physical address. */
    if ((uintptr_t)dt < 0xffff000000000000ULL) {
        printf("RUBY DUMP stage=0 DT not a kernel VA; skip\n");
        return;
    }
    for (i = 0; i < sizeof(hdr) && i < size; i++)
        hdr[i] = dt[i];
    for (i = 0; i + 4 <= sizeof(hdr); i += 4)
        printf("RUBY DUMP stage=0 DT[%u]=%02x%02x%02x%02x\n",
            (unsigned)i, hdr[i], hdr[i + 1], hdr[i + 2], hdr[i + 3]);
}

static void
ruby_dump_dt_strings(void)
{
    const uint8_t *dt = (const uint8_t *)PE_state.deviceTreeHead;
    vm_size_t size = PE_state.deviceTreeSize;
    vm_size_t limit, i;
    const char *needles[4] = { "usb", "mtu3", "phy", "xhci" };
    int n, found = 0;

    if (!dt || size < 16)
        return;
    if ((uintptr_t)dt < 0xffff000000000000ULL)
        return;
    limit = size > (256u * 1024u) ? (256u * 1024u) : size;
    for (n = 0; n < 4 && found < 4; n++) {
        const char *nd = needles[n];
        vm_size_t nl = strlen(nd);

        for (i = 0; i + nl + 8 < limit && found < 4; i++) {
            if (dt[i] == (uint8_t)nd[0] &&
                memcmp(dt + i, nd, nl) == 0) {
                char s[9];
                int k;

                for (k = 0; k < 8; k++) {
                    uint8_t c = dt[i + k];

                    s[k] = (c >= 0x20 && c < 0x7f) ? (char)c : '.';
                }
                s[8] = 0;
                printf("RUBY DUMP stage=0 DTSTR %s off=0x%x [%s]\n",
                    nd, (unsigned)i, s);
                found++;
                i += 32;
            }
        }
    }
}

/*
 * 0311: read-only identity probe.  The ADT root/chosen carry the keys that
 * a real iBoot fills from syscfg/macaddr; a bring-up boot leaves them
 * absent, and MobileGestalt consumers then behave differently.  Print only
 * presence/size/first bytes; the values are synthetic (no device data).
 * Gated by ruby_iddump=1, default off; no writes, no other side effects.
 */
static void
ruby_dump_ident_props(const char *path, DTEntry entry,
    const char *const *names, int count)
{
    int i;

    for (i = 0; i < count; i++) {
        void const *prop = NULL;
        unsigned int len = 0;
        unsigned int j;

        if (SecureDTGetProperty(entry, names[i], &prop, &len) != kSuccess ||
            prop == NULL) {
            printf("RUBY IDENT %s %s absent\n", path, names[i]);
            continue;
        }
        printf("RUBY IDENT %s %s len=%u", path, names[i], len);
        for (j = 0; j < len && j < 8; j++)
            printf(" %02x", ((const uint8_t *)prop)[j]);
        printf("\n");
    }
}

static void
ruby_dump_ident(void)
{
    static const char *const root_props[] = {
        "serial-number", "mlb-serial-number", "model-number",
        "region-info", "regulatory-model-number", "platform-name",
    };
    static const char *const chosen_props[] = {
        "board-id", "mac-address-wifi0", "mac-address-bluetooth0",
        "software-behavior",
    };
    DTEntry root, chosen;

    printf("RUBY IDENT: dump\n");
    if (SecureDTLookupEntry(NULL, "/", &root) == kSuccess)
        ruby_dump_ident_props("/", root, root_props,
            (int)(sizeof(root_props) / sizeof(root_props[0])));
    else
        printf("RUBY IDENT / missing\n");
    if (SecureDTLookupEntry(NULL, "/chosen", &chosen) == kSuccess)
        ruby_dump_ident_props("/chosen", chosen, chosen_props,
            (int)(sizeof(chosen_props) / sizeof(chosen_props[0])));
    else
        printf("RUBY IDENT /chosen missing\n");
}

void
ruby_usb_probe(void)
{
    int enable = 1;   /* 0349: was rubyusb=1 */
    int probe = 0;
    int usbirq = 1;   /* 0349: was rubyusbirq=1 */
    int qmuirq = 1;   /* 0349: was rubyqmuirq=1 */
    int pad = 1;      /* 0349: was rubypad=1 */
    int dmauc = 1;    /* 0349: was rubydmauc=1 */
    int rxskip = 0;
    int txreset = 1;  /* 0349: was ruby_txreset=1 */
    int txreplay = 0;
    int txdone = 1;
    int txsalv = 1;  /* 0349: was ruby_txsalv=1 */
    int txsoften = 1; /* 0349: was ruby_txsoften=1 */
    int lpmhrwe = 1;
    int usb2parity = 1;
    int usbintr = 1;
    int lpmmask = 1;
    int txslot = 2;
    int txfifo = 1;
    int txgpd = 2048; /* 0349: was ruby_txgpd=2048 */
    int txgpdnum = 64;
    int rxgpdnum = 16;
    int inflight = 16;
    int rxslot = 2;
    int rxuc = 1;
    int rxbuf = 2048; /* 0349: was ruby_rxbuf=2048 */
    int winusb = 4;   /* 0349: was rubywinusb=4 */
    int clr01 = 1;    /* 0349: was ruby_clr01=1 */
    int qisar1w = 1;
    vm_offset_t ippc, mac, phy, gpio, ifrao;
    uint32_t c0, c2, u3, u2, rst;
    uint32_t s1, s2, v, off;

    PE_parse_boot_argn("rubyusb", &enable, sizeof(enable));
    PE_parse_boot_argn("rubyprobe", &probe, sizeof(probe));
    PE_parse_boot_argn("rubyusbirq", &usbirq, sizeof(usbirq));
    PE_parse_boot_argn("rubyqmuirq", &qmuirq, sizeof(qmuirq));
    PE_parse_boot_argn("rubypad", &pad, sizeof(pad));
    PE_parse_boot_argn("rubydmauc", &dmauc, sizeof(dmauc));
    PE_parse_boot_argn("rubyusbcmd", &ruby_acm_cmd, sizeof(ruby_acm_cmd));
    {
        int enumprof = 3;   /* 0349: was ruby_enum=3; unset sentinel was -1 */

        PE_parse_boot_argn("ruby_enum", &enumprof, sizeof(enumprof));
        if (enumprof >= 0 && enumprof <= 3) {
            ruby_enum_profile = enumprof;
            ruby_acm_cmd = (enumprof != 0);
        } else {
            ruby_enum_profile = ruby_acm_cmd ? 1 : 0;
        }
        /* 0348: ruby_zlp/ruby_echo parses retired; 0347 runtime values
         * were 0 and enum!=0-derived (echo follows ACM), kept as-is. */
        ruby_echo_en = (ruby_acm_cmd != 0);
    }
    /* 0348: ruby_txep/ruby_txfbase/ruby_rxep parses retired; enum!=0
     * pinned the TX shape and sel=1 is the only verified RX ring. */
    ruby_tx_ep_sel = 1;
    ruby_txfbase = 0;
    ruby_tx_ring_select((uint32_t)ruby_tx_ep_sel);
    ruby_rx_ep_sel = 1;
    ruby_rx_ring_select(1);
    printf("RUBY USB: 0334b2 txep=%d rxep=%d rxcsr=%04x rq=%04x "
        "hiar=%04x\n", ruby_tx_ep_sel, ruby_rx_ep_sel,
        ruby_rx_csr0_off, ruby_rq_csr_off, ruby_rq_hiar_off);
    {
        int bell = 1;  /* 0349: was ruby_txbell=1 */
        uint32_t bellms = 1;

        /* 0348: ruby_cfg_pre/ruby_qstart_cfg/ruby_qstart_keep/
         * ruby_tx_eprst_bit parses retired (never set on a verified
         * boot).  ruby_qstart_keep keeps its variable: the salvage
         * path reads it; pinned at compiled default 0. */
        PE_parse_boot_argn("ruby_txbell", &bell, sizeof(bell));
        PE_parse_boot_argn("ruby_txbell_ms", &bellms, sizeof(bellms));
        /* 0348 (position restored to the 0347 sequence): the retired
         * parses read 0 on every verified boot; pinned here exactly
         * where their 0347 assignments lived. */
        ruby_zlp_en = 0;
        ruby_cfg_pre = 0;
        ruby_qstart_cfg = 0;
        ruby_qstart_keep = 0;   /* salvage path reads it */
        ruby_txeprst_en = 0;
        ruby_lpm_fc_en = 0;
        ruby_devrst_pre_en = 0;
        ruby_qisar0_isr_en = 0;
        ruby_txbell_en = (bell == 1);
        if (bellms < 1)
            bellms = 1;
        if (bellms > 100)
            bellms = 100;
        ruby_txbell_ms = bellms;
        ruby_tx_eprst_bit = 1u << (16 + ((ruby_tx_ep_sel == 3) ? 3 : 1));
    }
    for (uint32_t di = 0; di < sizeof(ruby_dev_desc); di++)
        ruby_dev_desc[di] = ruby_dev_desc_base[di];
    for (uint32_t si = 0; si < sizeof(ruby_str_ser); si++)
        ruby_str_ser[si] = ruby_str_ser_base[si];
    ruby_str_ser[8] = (uint8_t)('0' + ruby_enum_profile);
    if (ruby_enum_profile == 3) {
        /* ruby: CDC-ECM, a different PID so hosts never mix it with P2 */
        ruby_dev_desc[4] = 0x02;    /* bDeviceClass: CDC */
        ruby_dev_desc[5] = 0x00;
        ruby_dev_desc[6] = 0x00;
        ruby_dev_desc[10] = 0x03;   /* idProduct 0x0003 */
        ruby_dev_desc[11] = 0x00;
    }
    if (ruby_enum_profile == 2) {
        ruby_dev_desc[4] = 0xEF;    /* bDeviceClass: Misc */
        ruby_dev_desc[5] = 0x02;    /* bDeviceSubClass: Common */
        ruby_dev_desc[6] = 0x01;    /* bDeviceProtocol: IAD */
    }
    ruby_irq_mode = (enable == 1 && usbirq == 1);
    ruby_qmu_irq_mode = (ruby_irq_mode && qmuirq == 1);
    ruby_pad_mode = (pad == 1);
    ruby_dma_uc = (dmauc == 1);
    PE_parse_boot_argn("ruby_rxskip", &rxskip, sizeof(rxskip));
    ruby_rx_skip_en = (rxskip == 1);
    PE_parse_boot_argn("ruby_txreset", &txreset, sizeof(txreset));
    /* 0347: 0345/0346 added the assignments but missed the parses, so
     * both knobs read 0 at runtime regardless of cmdline (docs/199). */
    PE_parse_boot_argn("ruby_txsalv", &txsalv, sizeof(txsalv));
    PE_parse_boot_argn("ruby_txsoften", &txsoften, sizeof(txsoften));
    ruby_txreset_en = (txreset == 1);
    ruby_txsalv_en = (txsalv == 1);
    ruby_txsoften_en = (txsoften == 1);
    /* 0348: ruby_txeprst/ruby_noise parses retired (both read 0 on
     * every verified boot). */
    PE_parse_boot_argn("ruby_txreplay", &txreplay, sizeof(txreplay));
    ruby_txreplay_en = (txreplay == 1);
    PE_parse_boot_argn("ruby_txdone", &txdone, sizeof(txdone));
    ruby_txdone_en = (txdone == 1);
    PE_parse_boot_argn("ruby_lpmhrwe", &lpmhrwe, sizeof(lpmhrwe));
    ruby_lpmhrwe_en = (lpmhrwe == 1);
    PE_parse_boot_argn("ruby_usb2parity", &usb2parity, sizeof(usb2parity));
    ruby_usb2parity_en = (usb2parity == 1);
    PE_parse_boot_argn("ruby_usbintr", &usbintr, sizeof(usbintr));
    ruby_usbintr_en = (usbintr == 1);
    PE_parse_boot_argn("ruby_lpmmask", &lpmmask, sizeof(lpmmask));
    ruby_lpmmask_en = (lpmmask == 1);
    PE_parse_boot_argn("ruby_txslot", &txslot, sizeof(txslot));
    if (txslot < 0)
        txslot = 0;
    if (txslot > 7)
        txslot = 7;
    ruby_txslot = txslot;
    PE_parse_boot_argn("ruby_txgpd", &txgpd, sizeof(txgpd));
    if (txgpd < 64)
        txgpd = 64;
    if (txgpd > RUBY_TX_GPD_MAX)
        txgpd = RUBY_TX_GPD_MAX;
    ruby_tx_gpd_len = (uint32_t)txgpd;
    PE_parse_boot_argn("ruby_txgpd_num", &txgpdnum, sizeof(txgpdnum));
    if (txgpdnum < 8)
        txgpdnum = 8;
    if (txgpdnum > RUBY_GPD_NUM)
        txgpdnum = RUBY_GPD_NUM;
    ruby_tx_ring_n = (uint32_t)txgpdnum;
    PE_parse_boot_argn("ruby_rxgpd_num", &rxgpdnum, sizeof(rxgpdnum));
    if (rxgpdnum < 4)
        rxgpdnum = 4;
    if (rxgpdnum > RUBY_RX_GPD_NUM)
        rxgpdnum = RUBY_RX_GPD_NUM;
    ruby_rx_ring_n = (uint32_t)rxgpdnum;
    PE_parse_boot_argn("ruby_inflight", &inflight, sizeof(inflight));
    if (inflight < 1)
        inflight = 1;
    if (inflight >= (int)ruby_tx_ring_n)
        inflight = (int)ruby_tx_ring_n - 1;
    ruby_inflight_max = (uint32_t)inflight;
    PE_parse_boot_argn("ruby_rxslot", &rxslot, sizeof(rxslot));
    if (rxslot < 0)
        rxslot = 0;
    if (rxslot > 7)
        rxslot = 7;
    ruby_rx_slot = (uint32_t)rxslot;
    PE_parse_boot_argn("ruby_rxuc", &rxuc, sizeof(rxuc));
    ruby_rx_uc = (rxuc != 0);
    PE_parse_boot_argn("ruby_txfifo", &txfifo, sizeof(txfifo));
    ruby_txfifo_en = (txfifo == 1);
    /* 0348: ruby_cfgrst/ruby_recover parses retired (0291 default ==
     * verified value; recover mask stays at compiled 0). */
    PE_parse_boot_argn("ruby_rxbuf", &rxbuf, sizeof(rxbuf));
    if (rxbuf < 64)
        rxbuf = 64;
    if (rxbuf > RUBY_RX_BUF_MAX)
        rxbuf = RUBY_RX_BUF_MAX;
    ruby_rx_buf_size = (uint32_t)rxbuf;
    PE_parse_boot_argn("rubywinusb", &winusb, sizeof(winusb));
    if (winusb < 0)
        winusb = 0;
    if (winusb > 4)
        winusb = 0;
    ruby_winusb_mode = winusb;
    if ((ruby_winusb_mode == 1 || ruby_winusb_mode == 2) &&
        (ruby_enum_profile == 0 || ruby_enum_profile == 2)) {
        ruby_dev_desc[2] = 0x01;
        ruby_dev_desc[3] = 0x02;
    }
    if (ruby_winusb_mode == 4) {
        /*
         * 0332i: Windows caches "no MS OS descriptor" per VID/PID/
         * bcdDevice, so mode 4 bumps bcdDevice 0x0211 -> 0x0212 to make
         * the 0xEE WCID probe run again.  bcdUSB stays 2.00.
         */
        ruby_dev_desc[12] = 0x12;
        ruby_dev_desc[13] = 0x02;
    }
    {
        /* 0348: rubyusb_hotplug/rubyusb_susp parses retired; the
         * flags stay (port.c IRQ paths read them), pinned at 0. */
        ruby_usb_hotplug_on = 0;
        ruby_susp_on = 0;
    }
    printf("RUBY 0332: bcdusb=%02x%02x bcddev=%02x%02x winusb=%d bos=%d "
        "msos_iface=%d ms10=%d rescue ep=01/81 kept ",
        ruby_dev_desc[3], ruby_dev_desc[2],
        ruby_dev_desc[13], ruby_dev_desc[12],
        ruby_winusb_mode,
        ((ruby_winusb_mode == 1 || ruby_winusb_mode == 2) &&
         (ruby_enum_profile == 0 || ruby_enum_profile == 2)) ? 1 : 0,
        (ruby_enum_profile == 0) ? 0 : ((ruby_enum_profile == 2) ? 2 : -1),
        ruby_winusb_mode == 4 ? 1 : 0);
    PE_parse_boot_argn("ruby_clr01", &clr01, sizeof(clr01));
    ruby_clr01_en = (clr01 == 1);
    PE_parse_boot_argn("ruby_qisar1_w", &qisar1w, sizeof(qisar1w));
    ruby_qisar1_w_en = (qisar1w != 0);
    /* 0348: ruby_qisar0_isr/ruby_lpm_fc/ruby_devrst_pre parses retired
     * (all read 0 on every verified boot). */
    ruby_probe_enabled = (probe == 1);
    ruby_ep2log_on = 0;   /* 0348: rubyep2log retired, default off */
    printf("RUBY USB: 0265 tx probe ready (read-only)\n");
    printf("RUBY USB: 0266 rx probe ready (read-only)\n");
    printf("RUBY USB: 0267 rx skip=%d (rxskip=1 enables)\n",
        ruby_rx_skip_en);
    printf("RUBY USB: 0277 tx replay=%d\n", ruby_txreplay_en);
    printf("RUBY USB: 0347 txsalv=%d txsoften=%d replay=%d\n",
        ruby_txsalv_en, ruby_txsoften_en, ruby_txreplay_en);
    printf("RUBY USB: 0279 txdone snap=%d\n", ruby_txdone_en);
    printf("RUBY USB: 0283 lpm_hrwe=%d\n", ruby_lpmhrwe_en);
    printf("RUBY USB: 0285 usb2 parity=%d intr=%d\n",
        ruby_usb2parity_en, ruby_usbintr_en);
    printf("RUBY USB: 0287 lpmmask=%d\n", ruby_lpmmask_en);
    printf("RUBY USB: 0298 clr01=%d qisar1_w=%d qisar0_isr=%d\n",
        ruby_clr01_en, ruby_qisar1_w_en, ruby_qisar0_isr_en);
    printf("RUBY USB: 0299 rxbuf=%u\n", ruby_rx_buf_size);
    /* 0300 content gate: grep this string in the built kernel. */
    printf("RUBY USB: 0300 qmu-only txreset=%d txeprst=%d txreplay=%d\n",
        ruby_txreset_en, ruby_txeprst_en, ruby_txreplay_en);
    /* 0301 content gate. */
    printf("RUBY USB: 0301 enum=%d\n", ruby_enum_profile);
    printf("RUBY USB: 0302 echo=%d\n", ruby_echo_en);
    printf("RUBY USB: 0304 qstart_keep=%d "
        "txbell=%d/%ums txeprst=0x%x\n",
        ruby_qstart_keep,
        ruby_txbell_en, ruby_txbell_ms, ruby_tx_eprst_bit);
    printf("RUBY USB: 0305 txwatch progress-init\n");
    printf("RUBY USB: 0308 acr3_bist=0\n");
    printf("RUBY USB: 0309 txgpd=%u txring=%u inf=%u rxbuf=%u "
        "rxring=%u rxslot=%u txslot=%d\n",
        ruby_tx_gpd_len, ruby_tx_ring_n, ruby_inflight_max,
        ruby_rx_buf_size, ruby_rx_ring_n, ruby_rx_slot, ruby_txslot);
    printf("RUBY USB: 0310 rxuc=%d\n", ruby_rx_uc);
    printf("RUBY USB: probe writes %s\n",
        ruby_probe_enabled ? "enabled" : "locked");
    printf("RUBY USB: EP2 log %s\n",
        ruby_ep2log_on ? "on" : "off");
    printf("RUBY USB: EP2 frames %s (rubypad=%d)\n",
        ruby_pad_mode ? "padded 512 (hdr v2 24 B)" : "legacy 511 (hdr 16 B)",
        pad);
    printf("RUBY USB: EP2 ring dma %s (rubydmauc=%d)\n",
        ruby_dma_uc ? "uncached" : "cached", dmauc);
    printf("RUBY USB: ACM=%d lc=%u lc_set=%u cs_set=%u\n", ruby_acm_cmd, ruby_acm_line_coding[0] | (ruby_acm_line_coding[1] << 8) | (ruby_acm_line_coding[2] << 16) | (ruby_acm_line_coding[3] << 24), ruby_acm_line_coding_set, ruby_acm_control_state_set);
    if (ruby_irq_mode)
        printf("RUBY USB: QMU irq %s (rubyqmuirq=%d)\n",
            ruby_qmu_irq_mode ? "on" : "off", qmuirq);
    if (enable != 1) {
        printf("RUBY USB: disabled (rubyusb=%d)\n", enable);
        return;
    }

    printf("RUBY USB: probe start (P8 sequence)\n");

    ippc = ml_io_map(IPPC_PA, IPPC_SIZE);
    mac = ml_io_map(MTU3_PA, MTU3_SIZE);
    phy = ml_io_map(PHY_PA, PHY_SIZE);
    gpio = ml_io_map(GPIO_PA, GPIO_SIZE);
    ifrao = ml_io_map(IFRAO_PA, IFRAO_SIZE);
    if (ippc == 0 || mac == 0 || phy == 0 || gpio == 0 || ifrao == 0) {
        printf("RUBY USB: mmio map failed\n");
        return;
    }
    ruby_gpio_base = gpio;
    ruby_ifrao_base = ifrao;
    ruby_ep_init();  /* 0218: EP table + lock group + composite buf */
    ruby_usb_io_init();
    ruby_tty_init();
    ruby_raw_init();
    if (ruby_tx_ep_sel == 3) {
        ruby_eps[3].addr = 0x83;
        ruby_eps[3].mps = 512;
        ruby_eps[3].type = RUBY_EP_TYPE_BULK;
        ruby_eps[3].dir = RUBY_EP_DIR_IN;
    }
    /* 0199: clock-audit maps; a failed map just keeps the region closed. */
    ruby_topckgen_base = ml_io_map(TOPCKGEN_PA, TOPCKGEN_SIZE);
    ruby_apmixed_base = ml_io_map(APMIXED_PA, APMIXED_SIZE);
    /*
     * 0196: the IRQ service workloop can run as soon as it is activated,
     * and the reattach handoff uses these bases, so publish them before
     * the boot window instead of at its end (the old late assignment is
     * kept below; both are idempotent).
     */
    ruby_mac_base = mac;
    ruby_ippc_base = ippc;
    ruby_phy_base = phy;

    if (ruby_rd32(ifrao, 0xac) & (1u << 1)) {
        printf("RUBY USB: SSUSB clock gated; skipped\n");
        return;
    }

    if (ruby_probe_init() != 0)
        printf("RUBY USB: probe init failed\n");

    if (ruby_dump_on()) {
        ruby_dump_dt();
        ruby_dump_dt_strings();
        ruby_dump_regs(0, ippc, mac, 0);
    }
    /* 0348: ruby_iddump retired (was: if (iddump) ruby_dump_ident()). */
    c0 = ruby_rd32(ippc, 0x00);
    c2 = ruby_rd32(ippc, 0x08);
    u3 = ruby_rd32(ippc, 0x30);
    u2 = ruby_rd32(ippc, 0x50);
    rst = ruby_rd32(ippc, 0x98);

    /*
     * 0187: vendor order is rscs_init (PHY init + power_on + slew
     * calibration) -> ssusb_ip_sw_reset -> mtu3_hw_init (device reset
     * and port enable).  Run the PHY block before the IP global reset
     * and the U3D device/port enable.
     */
    ruby_usb_u3_phy_on(phy);
    ruby_usb_u2_phy_on(phy);
    delay(1000);

    /* Global IP reset pulse, then release it. */
    ruby_wr32(ippc, 0x00, c0 | C0_SW_RST);
    delay(200);
    ruby_wr32(ippc, 0x00, c0 & ~C0_SW_RST);
    delay(200);

    /*
     * 0293: vendor hw_init resets the device module before enabling the
     * ports (mtu3_device_reset -> mtu3_device_enable).  The default keeps
     * the historical order; ruby_devrst_pre=1 selects vendor order.
     */
    if (ruby_devrst_pre_en) {
        ruby_wr32(ippc, 0x98, rst | DEV_SW_RST);
        delay(200);
        ruby_wr32(ippc, 0x98, rst & ~DEV_SW_RST);
        delay(200);
    }

    /* Device IP on; U2/U3 ports enabled; OTG/dual. */
    ruby_wr32(ippc, 0x08, c2 & ~C2_DEV_PDN);
    u3 = (u3 & ~(U3_DIS | U3_PDN | U3_HOST_SEL)) | U3_DUAL_MODE;
    u2 = (u2 & ~(U2_DIS | U2_PDN | U2_HOST)) | U2_OTG_SEL;
    ruby_wr32(ippc, 0x30, u3);
    ruby_wr32(ippc, 0x50, u2);

    if (!ruby_devrst_pre_en) {
        ruby_wr32(ippc, 0x98, rst | DEV_SW_RST);
        delay(200);
        ruby_wr32(ippc, 0x98, rst & ~DEV_SW_RST);
    }

    if (ruby_usb_wait_sts(ippc, &s1, &s2) != 0)
        printf("RUBY USB: IPPC sts timeout (s1=0x%08x s2=0x%08x)\n", s1, s2);
    else
        printf("RUBY USB: IPPC ready (s1=0x%08x s2=0x%08x)\n", s1, s2);

    /* Device PHY mode: IDDIG forced; D+ stays down until the attach step. */
    v = ruby_rd32(phy, PHY_U2_DTM1);
    v |= DTM1_FORCE_IDDIG | DTM1_RG_IDDIG;
    ruby_wr32(phy, PHY_U2_DTM1, v);

    /*
     * 0308: never enable the PHY pull-up/down BIST.  The vendor keeps
     * ACR3=0xc0040000/0xc0040200 (BIST clear); with BIST on, an idle TX
     * endpoint answers an IN with no handshake at all (host XactErr), so
     * the first write->read of every session failed.
     */
    v = ruby_rd32(phy, PHY_U2_ACR3);
    v &= ~(ACR3_PUPD_BIST_EN | ACR3_EN_PU_DP);
    ruby_wr32(phy, PHY_U2_ACR3, v);

    /* PS5169 enable on GPIO121. */
    v = ruby_rd32(gpio, GPIO_PINMUX_121);
    v &= ~(0xfu << 4);
    ruby_wr32(gpio, GPIO_PINMUX_121, v);
    v = ruby_rd32(gpio, GPIO_DIR3);
    v |= GPIO121_BIT;
    ruby_wr32(gpio, GPIO_DIR3, v);
    v = ruby_rd32(gpio, GPIO_DO3);
    v |= GPIO121_BIT;
    ruby_wr32(gpio, GPIO_DO3, v);

    /* MAC: high-speed, force VBUS, device config; soft-connect stays off. */
    ruby_wr32(mac, LV1IECR - MTU3_PA, ~0u);
    v = ruby_rd32(mac, USB3_CONFIG - MTU3_PA);
    ruby_wr32(mac, USB3_CONFIG - MTU3_PA, v & ~(1u << 0));
    v = ruby_rd32(mac, PM_CTRL - MTU3_PA);
    ruby_wr32(mac, PM_CTRL - MTU3_PA,
        (v | (1u << 5)) & ~((1u << 6) | (1u << 0)));
    ruby_wr32(mac, DEVICE_CONF - MTU3_PA, 0);

    /* 0283: vendor hw_init sets U3D_POWER_MANAGEMENT.LPM_HRWE (bit 10),
     * automatic hardware resume from L1.  Vendor live pm=0x64f1, ours
     * 0x60f1; ruby_lpmhrwe=0 keeps the old value for the A/B. */
    if (ruby_lpmhrwe_en) {
        v = ruby_rd32(mac, PM_CTRL - MTU3_PA);
        ruby_wr32(mac, PM_CTRL - MTU3_PA, v | (1u << 10));
        printf("RUBY USB: lpm hrwe 0x%08x\n",
            ruby_rd32(mac, PM_CTRL - MTU3_PA));
    }
    /*
     * 0293: vendor LPM flow-control parity.  The vendor clears
     * U3D_USB2_EPCTL_LPM_FC_CHK (0x0860) in hw_init and, at HS, stalls
     * BESL/BESLD in PM_CTRL (bit14/13).  Off by default; the A/B arm is
     * ruby_lpm_fc=1.
     */
    if (ruby_lpm_fc_en) {
        ruby_wr32(mac, 0x0860, 0);
        v = ruby_rd32(mac, PM_CTRL - MTU3_PA);
        ruby_wr32(mac, PM_CTRL - MTU3_PA,
            v | (1u << 13) | (1u << 14));
        printf("RUBY USB: 0293 lpm_fc 0860=%08x pm=%08x\n",
            ruby_rd32(mac, 0x0860), ruby_rd32(mac, PM_CTRL - MTU3_PA));
    }

    /* 0285: vendor USB2 parity (0x2414/0x2418/0x2444) plus a read-only
     * init snapshot.  The two groups have independent boot-arg gates. */
    if (ruby_usb2parity_en) {
        v = ruby_rd32(mac, 0x2414);
        ruby_wr32(mac, 0x2414, v | 0x400u);
        ruby_wr32(mac, 0x2444, 0xa4f0u);
        v = ruby_rd32(mac, 0x244c);
        ruby_wr32(mac, 0x244c, v | 0x1u);
    }
    if (ruby_usbintr_en) {
        v = ruby_rd32(mac, 0x2418);
        ruby_wr32(mac, 0x2418, v | 0x1u);
    }
    printf("RUBY USB: 0285 usb2 parity done (2414=%08x 2418=%08x 2444=%08x)\n",
        ruby_rd32(mac, 0x2414), ruby_rd32(mac, 0x2418),
        ruby_rd32(mac, 0x2444));

    /* 0287: vendor LPM parity.  0x0828 U3D_USB2_EPCTL_LPM: the vendor
     * driver enables the L1 exit check for its endpoints (EP0-3 IN,
     * EP1-2 OUT); 0x1410 bit2 SOFT_U3_EXIT_EN is cleared by vendor
     * hw_init.  ruby_lpmmask=0 keeps the 0286 state for the A/B. */
    if (ruby_lpmmask_en) {
        ruby_wr32(mac, 0x0828, 0x0006000fu);
        v = ruby_rd32(mac, 0x1410);
        ruby_wr32(mac, 0x1410, v & ~(1u << 2));
        printf("RUBY USB: 0287 lpmmask done (0828=%08x 1410=%08x)\n",
            ruby_rd32(mac, 0x0828), ruby_rd32(mac, 0x1410));
    }
    printf("RUBY USB USB2 INIT 2400..2470:\n");
    for (off = 0x2400; off <= 0x2470; off += 0x10)
        printf("RUBY USB USB2I %04x: %08x %08x %08x %08x\n",
            off, ruby_rd32(mac, off), ruby_rd32(mac, off + 4),
            ruby_rd32(mac, off + 8), ruby_rd32(mac, off + 0xc));

    /* 0286: read-only EPCTL / MAC CSR init slices, same windows the
     * vendor peek dumps at runtime. */
    printf("RUBY USB EPCTL INIT 0800..0830:\n");
    for (off = 0x0800; off <= 0x0830; off += 0x10)
        printf("RUBY USB EPCTLI %04x: %08x %08x %08x %08x\n",
            off, ruby_rd32(mac, off), ruby_rd32(mac, off + 4),
            ruby_rd32(mac, off + 8), ruby_rd32(mac, off + 0xc));
    printf("RUBY USB MACCSR INIT 1400..1430:\n");
    for (off = 0x1400; off <= 0x1430; off += 0x10)
        printf("RUBY USB MACCSRI %04x: %08x %08x %08x %08x\n",
            off, ruby_rd32(mac, off), ruby_rd32(mac, off + 4),
            ruby_rd32(mac, off + 8), ruby_rd32(mac, off + 0xc));

    /* 0185/0272: the vendor runs with bit21 clear; the old noise quirk
     * stays behind ruby_noise=1 for A/B. */
    v = ruby_rd32(mac, BUS_PERFORMANCE - MTU3_PA);
    if (ruby_noise_en)
        v |= BUS_PERF_NOISE_STILL_TR;
    else
        v &= ~BUS_PERF_NOISE_STILL_TR;
    ruby_wr32(mac, BUS_PERFORMANCE - MTU3_PA, v);
    printf("RUBY USB: bus perf 0x%08x (noise=%d)\n",
        ruby_rd32(mac, BUS_PERFORMANCE - MTU3_PA), ruby_noise_en);

    v = ruby_rd32(ippc, 0x50);
    ruby_wr32(ippc, 0x50, v & ~U2_OTG_SEL);

    /*
     * Detach window.  The bootloader leaves D+ up, so the host never sees a
     * disconnect across the bootloader->kernel handoff and often stops
     * enumerating; hold both layers down for 150 ms (MAC soft-connect is
     * already off above, the PHY pull-up went down with the PHY setup) and
     * clean EP0 while nothing can reach it.
     */
    /* 0330: validate the queue axes and publish the FIFO map before
     * anything reprograms the endpoints.  Legal input keeps the
     * effective configuration identical to 0329a6. */
    ruby_usb_config_validate(mac);
    ruby_ep_test_init();

    printf("RUBY USB: detach 150 ms (PHY D+ down, soft-connect off)\n");
    ruby_ep0_quiet_reset(mac);
    delay(150000);

    /*
     * Arm EP0 and latch the host bus-reset flag before the pull-up makes
     * the device visible, so the first request is never met by an EP0
     * that is not ready yet.
     */
    ruby_ep0_set_maxpacket(mac);
    v = ruby_rd32(mac, MAC2_INTR_ENABLE_OFF);
    ruby_wr32(mac, MAC2_INTR_ENABLE_OFF, v | MAC2_INTR_RESET);

    v = ruby_rd32(mac, MISC_CTRL - MTU3_PA);
    ruby_wr32(mac, MISC_CTRL - MTU3_PA, v | 0x3u);

    if (ruby_irq_mode) {
        /*
         * 0196: hand EP0 + MAC2/reset to the IRQ service before the
         * pull-up makes the device visible.  Order per the plan: the
         * service handler is published first (prepare creates the
         * masked event source), then the MTU3 enable sets, then the
         * GIC line is unmasked (activate) -- an enabled group is never
         * left without a live consumer (enable-set <= service-set).
         * The RESUME/SUSPEND bits are count-only in this round.
         */
        ruby_usb_reset_check(mac);     /* arm the two-beat while idle */
        if (ruby_usb_irq_prepare() != 0) {
            printf("RUBY USB: irq service absent, staying on polling\n");
            ruby_irq_mode = 0;
            ruby_qmu_irq_mode = 0;
            ruby_wr32(mac, LV1IECR - MTU3_PA, ~0u);
            ruby_wr32(mac, EPIECR_OFF, ~0u);
        } else {
            ruby_wr32(mac, EPIESR_OFF, RUBY_IRQ_EPI_SET);
            if (ruby_qmu_irq_mode) {
                /*
                 * 0197: the QMU group joins the enable set together with
                 * its full service (drain-all action + workloop data
                 * plane, an enabled group is never left without a live
                 * consumer).  F6: QIER0/1 direct writes do not hold on
                 * this silicon (readback 0, the F5 0x2418 no-op shape) --
                 * the enables are set through QIESR0/1, mirroring the
                 * LV1IESR pattern.
                 */
                ruby_wr32(mac, LV1IESR_OFF,
                    RUBY_IRQ_LV1_SET | LV1_QMU_INTR);
                ruby_wr32(mac, QIESR0_OFF,
                    RUBY_QMU_TX_DONE | QMU_RX_DONE_BIT |
                    QMU_RX_DONE_BIT_EP1);
                ruby_wr32(mac, QIESR1_OFF, RUBY_QMU_QIER1_SET);
            } else {
                ruby_wr32(mac, LV1IESR_OFF, RUBY_IRQ_LV1_SET);
            }
            if (ruby_usb_hotplug_on) {
                ruby_wr32(mac, EPCTL_LINK_INTR_ENABLE_OFF,
                    EPCTL_LINK_SPEED_CHG);
                ruby_wr32(mac, LV1IESR_OFF, LV1_EPCTRL_INTR);
            }
            v = ruby_rd32(mac, MAC2_INTR_ENABLE_OFF);
            ruby_wr32(mac, MAC2_INTR_ENABLE_OFF,
                v | MAC2_INTR_RESET | MAC2_INTR_RESUME |
                MAC2_INTR_SUSPEND);
            if (ruby_usb_irq_activate() != 0) {
                printf("RUBY USB: irq activate failed, staying on "
                    "polling\n");
                ruby_irq_mode = 0;
                ruby_qmu_irq_mode = 0;
                ruby_wr32(mac, LV1IECR - MTU3_PA, ~0u);
                ruby_wr32(mac, EPIECR_OFF, ~0u);
            } else {
                printf("RUBY USB: irq service live (lv1ier=%08x "
                    "epier=%08x mac2en=%08x qier0=%08x qier1=%08x "
                    "hotplug=%d linken=%08x)\n",
                    ruby_rd32(mac, LV1IER_OFF),
                    ruby_rd32(mac, EPIER_OFF),
                    ruby_rd32(mac, MAC2_INTR_ENABLE_OFF),
                    ruby_rd32(mac, QIER0_OFF),
                    ruby_rd32(mac, QIER1_OFF),
                    ruby_usb_hotplug_on,
                    ruby_rd32(mac, EPCTL_LINK_INTR_ENABLE_OFF));
            }
        }
    }

    /* Attach: PHY pull-up first, then the MAC soft-connect. */
    v = ruby_rd32(phy, PHY_U2_ACR3);
    ruby_wr32(phy, PHY_U2_ACR3, v | ACR3_EN_PU_DP);
    delay(1000);
    v = ruby_rd32(mac, PM_CTRL - MTU3_PA);
    ruby_wr32(mac, PM_CTRL - MTU3_PA, v | (1u << 6) | (1u << 0));
    delay(2000);

    printf("RUBY USB: OTG 0x%08x PM 0x%08x MISC 0x%08x OP 0x%08x\n",
        ruby_rd32(ippc, 0x18), ruby_rd32(mac, PM_CTRL - MTU3_PA),
        ruby_rd32(mac, MISC_CTRL - MTU3_PA), ruby_rd32(mac, USB20_OP - MTU3_PA));
    printf("RUBY USB: PHY dtm1 0x%08x acr3 0x%08x GPIO121 dir3 0x%08x do3 0x%08x\n",
        ruby_rd32(phy, PHY_U2_DTM1), ruby_rd32(phy, PHY_U2_ACR3),
        ruby_rd32(gpio, GPIO_DIR3), ruby_rd32(gpio, GPIO_DO3));
    ruby_phy_base = phy;
    ruby_usb_ep0_window(mac, ippc, gpio);
    if (ruby_dump_on())
        ruby_dump_regs(1, ippc, mac, phy);
    printf("RUBY USB: soft-connect left on (P2b trace, no IRQ/DMA)\n");
}

#endif /* ARM64_BOARD_CONFIG_SWEET */
