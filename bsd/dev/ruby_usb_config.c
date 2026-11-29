/*
 * 0330: configuration/boundary layer.
 *
 * The queue axes have always been clamped silently, and the FIFO layout
 * had no EP0 reservation.  This module re-reads the raw boot arguments,
 * rejects anything outside the contract (with a bounded print), keeps
 * an EP0-first 512 B bitmap per direction, and prints the resulting map
 * once per boot.  Legal input (the 0328 cmdline) is left untouched.
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)

#include <sys/param.h>
#include <sys/systm.h>
#include <pexpert/pexpert.h>

#include "ruby_hal.h"
#include "ruby_usb_mac.h"
#include "ruby_usb_qmu.h"
#include "ruby_usb_config.h"

#define CFG_TXGP_DFLT       512u
#define CFG_TXGP_MAX        16384u
#define CFG_TXRING_DFLT     64u
#define CFG_INFLIGHT_DFLT   16u
#define CFG_RXRING_DFLT     16u
#define CFG_RXBUF_DFLT      512u
#define CFG_TXSLOT_DFLT     2
#define CFG_RXSLOT_DFLT     2u
#define CFG_TXFBASE_DFLT    0u

int
ruby_usb_fifo_init(struct ruby_usb_fifo *f, uint32_t total_units,
    uint32_t ep0_units)
{
    if (total_units == 0 || ep0_units == 0 || ep0_units >= total_units)
        return -1;
    f->total_units = total_units;
    f->ep0_units = ep0_units;
    f->used_units = ep0_units;
    f->free_units = total_units - ep0_units;
    f->bitmap = (ep0_units >= 32u) ? ~0u : ((1u << ep0_units) - 1u);
    return 0;
}

int
ruby_usb_fifo_alloc(struct ruby_usb_fifo *f, uint32_t unit)
{
    if (unit >= f->total_units)
        return -1;
    if (f->bitmap & (1u << unit))
        return -1;
    if (f->free_units <= f->ep0_units)      /* never eat the reserve */
        return -1;
    f->bitmap |= 1u << unit;
    f->used_units++;
    f->free_units--;
    return 0;
}

void
ruby_usb_fifo_release(struct ruby_usb_fifo *f, uint32_t unit)
{
    if (unit >= f->total_units || !(f->bitmap & (1u << unit)))
        return;
    f->bitmap &= ~(1u << unit);
    f->used_units--;
    f->free_units++;
}

static int
cfg_raw(const char *key, int dflt)
{
    int v = dflt;

    PE_parse_boot_argn(key, &v, sizeof(v));
    return v;
}

static void
cfg_reject(const char *key, int raw, uint32_t used)
{
    printf("RUBY CFG: 0330 reject %s=%d -> %u\n", key, raw, used);
}

static uint32_t
cfg_multiple(const char *key, int raw, uint32_t dflt, uint32_t min,
    uint32_t max)
{
    if (raw < 0)
        return dflt;
    if ((uint32_t)raw < min || (uint32_t)raw > max ||
        ((uint32_t)raw % RUBY_USB_FIFO_UNIT) != 0) {
        cfg_reject(key, raw, dflt);
        return dflt;
    }
    return (uint32_t)raw;
}

uint32_t ruby_usb_cfg_cap[4];

void
ruby_usb_config_validate(vm_offset_t mac)
{
    uint32_t cap_ep0, cap_tx, cap_rx, cap_info;
    uint32_t total_tx, total_rx, ep0_units;
    uint32_t tx_unit, rx_unit;
    struct ruby_usb_fifo ftx, frx;
    int raw;
    int bad = 0;

    cap_ep0 = ruby_rd32(mac, CAP_EP0FFSZ_OFF);
    cap_tx = ruby_rd32(mac, CAP_EPNTXFFSZ_OFF);
    cap_rx = ruby_rd32(mac, CAP_EPNRXFFSZ_OFF);
    cap_info = ruby_rd32(mac, CAP_EPINFO_OFF);
    ruby_usb_cfg_cap[0] = cap_ep0;
    ruby_usb_cfg_cap[1] = cap_tx;
    ruby_usb_cfg_cap[2] = cap_rx;
    ruby_usb_cfg_cap[3] = cap_info;
    total_tx = (cap_tx >= RUBY_USB_FIFO_UNIT && cap_tx <= 65536u) ?
        cap_tx : RUBY_USB_FIFO_TOTAL;
    total_rx = (cap_rx >= RUBY_USB_FIFO_UNIT && cap_rx <= 65536u) ?
        cap_rx : RUBY_USB_FIFO_TOTAL;
    ep0_units = (cap_ep0 >= RUBY_USB_FIFO_UNIT) ?
        (cap_ep0 / RUBY_USB_FIFO_UNIT) : 1u;
    if (ep0_units == 0 || ep0_units >= total_tx || ep0_units >= total_rx) {
        printf("RUBY CFG: 0330 bad caps ep0=%u tx=%u rx=%u, use defaults\n",
            cap_ep0, total_tx, total_rx);
        total_tx = RUBY_USB_FIFO_TOTAL;
        total_rx = RUBY_USB_FIFO_TOTAL;
        ep0_units = 1u;
        bad = 1;
    }

    /* ---- queue geometry: reject, never silently clamp ---- */
    raw = cfg_raw("ruby_txgpd", -1);
    if (raw >= 0 && ((uint32_t)raw < 64u || (uint32_t)raw > CFG_TXGP_MAX ||
        ((uint32_t)raw % RUBY_USB_FIFO_UNIT) != 0)) {
        cfg_reject("ruby_txgpd", raw, CFG_TXGP_DFLT);
        ruby_tx_gpd_len = CFG_TXGP_DFLT;
    }

    raw = cfg_raw("ruby_txgpd_num", -1);
    if (raw >= 0 && ((uint32_t)raw < 8u || (uint32_t)raw > RUBY_GPD_NUM)) {
        cfg_reject("ruby_txgpd_num", raw, CFG_TXRING_DFLT);
        ruby_tx_ring_n = CFG_TXRING_DFLT;
    }

    raw = cfg_raw("ruby_inflight", -1);
    if (raw >= 0 && ((uint32_t)raw < 1u ||
        (uint32_t)raw > ruby_tx_ring_n - 1u)) {
        uint32_t dflt = (CFG_INFLIGHT_DFLT < ruby_tx_ring_n - 1u) ?
            CFG_INFLIGHT_DFLT : ruby_tx_ring_n - 1u;
        cfg_reject("ruby_inflight", raw, dflt);
        ruby_inflight_max = dflt;
    }
    if (ruby_inflight_max >= ruby_tx_ring_n) {
        ruby_inflight_max = ruby_tx_ring_n - 1u;
        printf("RUBY CFG: 0330 keep one slot inf -> %u\n",
            ruby_inflight_max);
        bad = 1;
    }

    raw = cfg_raw("ruby_rxgpd_num", -1);
    if (raw >= 0 && ((uint32_t)raw < 4u ||
        (uint32_t)raw > RUBY_RX_GPD_NUM)) {
        cfg_reject("ruby_rxgpd_num", raw, CFG_RXRING_DFLT);
        ruby_rx_ring_n = CFG_RXRING_DFLT;
    }

    raw = cfg_raw("ruby_rxbuf", -1);
    if (raw >= 0 && ((uint32_t)raw < RUBY_USB_FIFO_UNIT ||
        (uint32_t)raw > RUBY_RX_BUF_MAX ||
        ((uint32_t)raw % RUBY_USB_FIFO_UNIT) != 0)) {
        cfg_reject("ruby_rxbuf", raw, CFG_RXBUF_DFLT);
        ruby_rx_buf_size = CFG_RXBUF_DFLT;
    }

    /* ---- FIFO map: EP0 first, then one 512 B unit per direction ---- */
    tx_unit = (ruby_txfbase != 0) ?
        (ruby_txfbase / RUBY_USB_FIFO_UNIT) : (uint32_t)ruby_txslot;
    rx_unit = ruby_rx_slot;
    if (ruby_usb_fifo_init(&ftx, total_tx / RUBY_USB_FIFO_UNIT, ep0_units) ||
        ruby_usb_fifo_init(&frx, total_rx / RUBY_USB_FIFO_UNIT, ep0_units)) {
        printf("RUBY CFG: 0330 fifo init failed tx=%u rx=%u ep0=%u\n",
            total_tx, total_rx, ep0_units);
        return;
    }
    if (ruby_usb_fifo_alloc(&ftx, tx_unit) != 0) {
        cfg_reject("ruby_txslot/txfbase", (int)tx_unit, CFG_TXSLOT_DFLT);
        ruby_txslot = CFG_TXSLOT_DFLT;
        ruby_txfbase = CFG_TXFBASE_DFLT;
        tx_unit = CFG_TXSLOT_DFLT;
        if (ruby_usb_fifo_alloc(&ftx, tx_unit) != 0)
            printf("RUBY CFG: 0330 tx fallback ENOSPC\n");
    }
    if (ruby_usb_fifo_alloc(&frx, rx_unit) != 0) {
        cfg_reject("ruby_rxslot", (int)rx_unit, CFG_RXSLOT_DFLT);
        ruby_rx_slot = CFG_RXSLOT_DFLT;
        rx_unit = CFG_RXSLOT_DFLT;
        if (ruby_usb_fifo_alloc(&frx, rx_unit) != 0)
            printf("RUBY CFG: 0330 rx fallback ENOSPC\n");
    }

    /* 0334b3: read-only FIFO budget probe.  It answers "can N extra
     * endpoint units (one 512 B unit per direction each) fit after the
     * EP0 reserve and the verified default pair?" without touching the
     * hardware or the default allocation. */
    {
        int fifo_plan = 0;

        PE_parse_boot_argn("ruby_fifo_plan", &fifo_plan,
            sizeof(fifo_plan));
        if (fifo_plan > 0) {
            uint32_t need = (uint32_t)fifo_plan;
            int txok = ftx.free_units >= need;
            int rxok = frx.free_units >= need;

            printf("RUBY CFG: 0334b3 fifo plan=%u tx=%s(%u) "
                "rx=%s(%u)\n", need,
                txok ? "ok" : "REJECT", ftx.free_units,
                rxok ? "ok" : "REJECT", frx.free_units);
            if (!txok || !rxok)
                bad = 1;
        }
    }

    printf("RUBY CFG: 0330 fifo unit=%u total_tx=%u total_rx=%u "
        "ep0=%u free_tx=%u free_rx=%u caps=%u/%u/%u/info%u\n",
        RUBY_USB_FIFO_UNIT, total_tx, total_rx, ep0_units * RUBY_USB_FIFO_UNIT,
        ftx.free_units * RUBY_USB_FIFO_UNIT, frx.free_units * RUBY_USB_FIFO_UNIT,
        cap_ep0, cap_tx, cap_rx, cap_info);
    printf("RUBY CFG: 0330 map ep0=[0,%u) tx=unit%u rx=unit%u txfbase=0x%x\n",
        ep0_units, tx_unit, ruby_rx_slot, ruby_txfbase);
    printf("RUBY CFG: 0330 validate %s txgpd=%u txring=%u inf=%u "
        "rxbuf=%u rxring=%u txslot=%d rxslot=%u\n",
        bad ? "ok-with-notes" : "ok",
        ruby_tx_gpd_len, ruby_tx_ring_n, ruby_inflight_max,
        ruby_rx_buf_size, ruby_rx_ring_n, ruby_txslot, ruby_rx_slot);
}

/*
 * 0334b4: real per-endpoint FIFO allocation (vendor ep_fifo_alloc).
 *
 * CAP_EP0FFSZ is EP0's own FIFO block, so the per-direction pool below
 * starts at its own address 0 -- which is exactly what the verified
 * EP1 TX/RX CSR2 values (FIFOADDR 0, SEGSIZE 9) program today.  Each
 * endpoint takes roundup_pow2(ceil(mps / 512)) * (slot + 1) units; the
 * TWRP register dump shows this IP running slot 2, i.e. 3 units per
 * endpoint, so only five endpoints fit per direction and the rest are
 * refused with a bounded print instead of overlapping segments.
 */
uint32_t ruby_epfifo_addr[2][16];
static int ruby_epfifo_mapped;
/* 0334b4: 0 is a legal FIFO address (EP1 sits at 0), so "unallocated"
 * needs its own sentinel. */
#define RUBY_EPFIFO_NONE 0xffffffffu

static int
epfifo_find(const struct ruby_usb_fifo *f, uint32_t units)
{
    uint32_t start, i;

    for (start = 0; start + units <= f->total_units; start++) {
        for (i = 0; i < units; i++)
            if (f->bitmap & (1u << (start + i)))
                break;
        if (i == units)
            return (int)start;
    }
    return -1;
}

int
ruby_epfifo_map(void)
{
    struct ruby_usb_fifo f[2];
    uint32_t dir, ep, units, total;

    if (ruby_epfifo_mapped)
        return 0;
    if (!ruby_usb_cfg_cap[1] || !ruby_usb_cfg_cap[2]) {
        printf("RUBY CFG: 0334b4 epfifo no caps\n");
        return -1;
    }
    for (dir = 0; dir < 2; dir++) {
        for (ep = 0; ep < 16u; ep++)
            ruby_epfifo_addr[dir][ep] = RUBY_EPFIFO_NONE;
        total = ((dir == 0) ? ruby_usb_cfg_cap[1] :
            ruby_usb_cfg_cap[2]) / RUBY_USB_FIFO_UNIT;
        if (total == 0 || total > 32u)
            return -1;
        f[dir].total_units = total;
        f[dir].ep0_units = 0;
        f[dir].used_units = 0;
        f[dir].free_units = total;
        f[dir].bitmap = 0;
    }
    for (ep = 1; ep <= 8; ep++) {
        for (dir = 0; dir < 2; dir++) {
            uint32_t slot = (dir == 0) ? (uint32_t)ruby_txslot :
                ruby_rx_slot;
            int start;

            units = slot + 1u;      /* vendor: seg 512 B x (slot + 1) */
            start = epfifo_find(&f[dir], units);
            if (start < 0) {
                ruby_epfifo_addr[dir][ep] = RUBY_EPFIFO_NONE;
                printf("RUBY CFG: 0334b4 epfifo %s ep%u REJECT "
                    "units=%u free=%u\n", dir ? "rx" : "tx", ep,
                    units, f[dir].free_units);
                continue;
            }
            f[dir].bitmap |= ((1u << units) - 1u) << start;
            f[dir].used_units += units;
            f[dir].free_units -= units;
            ruby_epfifo_addr[dir][ep] =
                (uint32_t)start * RUBY_USB_FIFO_UNIT;
            printf("RUBY CFG: 0334b4 epfifo %s ep%u addr=0x%x units=%u\n",
                dir ? "rx" : "tx", ep, ruby_epfifo_addr[dir][ep], units);
        }
    }
    ruby_epfifo_mapped = 1;
    printf("RUBY CFG: 0334b4 epfifo tx_free=%u rx_free=%u ep0_cap=%u\n",
        f[0].free_units, f[1].free_units, ruby_usb_cfg_cap[0]);
    return 0;
}

#endif /* ARM64_BOARD_CONFIG_SWEET */