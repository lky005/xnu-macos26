/*
 * 0329a6: L4-L6 gadget moved verbatim from ruby_usb.c.
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)

#include <sys/param.h>
#include <sys/systm.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <machine/machine_routines.h>
#include <vm/vm_kern.h>
#include <pexpert/pexpert.h>

#include "ruby_usb_ep.h"
#include "ruby_usb_io.h"
#include "ruby_usb_qmu.h"
#include "ruby_usb_plat.h"
#include "ruby_usb_mac.h"
#include "ruby_usb_ep_test.h"

extern int ruby_winusb_mode;
extern volatile int ruby_usb_suspended;
#include "ruby_battery.h"
#include "ruby_probe.h"
#include "ruby_usb_gadget.h"
#include "ruby_ecm.h"

static inline uint32_t
ruby_rd32(vm_offset_t base, uint32_t off)
{
    uint32_t v = *(volatile uint32_t *)(base + off);
    __asm__ volatile("dmb oshld" ::: "memory");
    return v;
}

static inline void
ruby_wr32(vm_offset_t base, uint32_t off, uint32_t v)
{
    *(volatile uint32_t *)(base + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

static inline uint8_t
ruby_rd8(vm_offset_t base, uint32_t off)
{
    return *(volatile uint8_t *)(base + off);
}

static inline void
ruby_wr16(vm_offset_t base, uint32_t off, uint16_t v)
{
    *(volatile uint16_t *)(base + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

#define EP0_STATE_IDLE  0u
#define EP0_STATE_WAIT_LINE_CODING 1u
static struct { uint8_t state; uint8_t buf[7]; } acm_ep0_rx = { EP0_STATE_IDLE, {0} };
struct ruby_func_desc {
    const uint8_t *desc;
    uint32_t       len;
    uint8_t        n_iface;
    uint8_t        n_eps;
};
struct ruby_composite {
    struct ruby_func_desc funcs[4];
    uint8_t              n_funcs;
};

/* 0223: Function registry (Linux usb_function analogue). Each function
 * owns its endpoints and a setup handler. CDC-ACM ready: one function may
 * own several interfaces (Iface0 Comm + Iface1 Data). */
struct ruby_function {
    const char *name;
    int (*setup)(vm_offset_t mac, uint32_t t, uint8_t type, uint8_t req,
                 uint32_t value, uint32_t index, uint32_t wlen);
    void (*configure)(vm_offset_t mac);
};
static struct ruby_function ruby_funcs[4];
static uint8_t ruby_n_funcs;
void ruby_func_register(const char *name,
    int (*setup)(vm_offset_t, uint32_t, uint8_t, uint8_t, uint32_t, uint32_t, uint32_t),
    void (*configure)(vm_offset_t))
{
    if (ruby_n_funcs < 4) {
        ruby_funcs[ruby_n_funcs].name = name;
        ruby_funcs[ruby_n_funcs].setup = setup;
        ruby_funcs[ruby_n_funcs].configure = configure;
        ruby_n_funcs++;
    }
}

/* 0332: the profile-2 vendor debug interface number is the MS OS 2.0
 * function-subset target; keep the config builder and the MS OS builder
 * tied to the same constant. */
#define RUBY_VENDOR_IFACE_P2 2u

uint8_t ruby_ecm_alt;          /* ruby ECM data interface alt */

uint32_t
ruby_build_cfg_desc(uint8_t *out)
{
    /* 0329a6 codegen guard: descriptor byte stores must stay unaligned-safe. */
    volatile uint8_t *vout = out;

    uint32_t off = 0;
    uint8_t n_eps_total = 0;
    uint32_t i;
    for (i = 0; i < RUBY_EP_MAX; i++) {
        if (!ruby_eps[i].valid || ruby_eps[i].addr == 0x00)
            continue;
        n_eps_total++;
    }
    if (ruby_enum_profile == 3) {
        /*
         * ruby CDC-ECM (ECM120): Config + Iface0 Comm (subclass 6) with
         * Header/Union/Ethernet functional descriptors and the notification
         * EP 0x83, Iface1 Data alt 0 (no EPs) and alt 1 (bulk 0x01/0x81).
         */
        vout[off++] = 9; vout[off++] = 2; vout[off++] = 0; vout[off++] = 0;
        vout[off++] = 2; vout[off++] = 1; vout[off++] = 0; vout[off++] = 0x80; vout[off++] = 250;
        vout[off++] = 9; vout[off++] = 4; vout[off++] = 0; vout[off++] = 0;
        vout[off++] = 1; vout[off++] = 0x02; vout[off++] = 0x06; vout[off++] = 0; vout[off++] = 0;
        vout[off++] = 5; vout[off++] = 0x24; vout[off++] = 0x00; vout[off++] = 0x10; vout[off++] = 0x01;
        vout[off++] = 5; vout[off++] = 0x24; vout[off++] = 0x06; vout[off++] = 0; vout[off++] = 1;
        /* Ethernet Networking: iMACAddress=4, stats 0, wMaxSegmentSize 1514,
         * no MC filters, no power filters */
        vout[off++] = 13; vout[off++] = 0x24; vout[off++] = 0x0F; vout[off++] = 4;
        vout[off++] = 0; vout[off++] = 0; vout[off++] = 0; vout[off++] = 0;
        vout[off++] = 0xEA; vout[off++] = 0x05; vout[off++] = 0; vout[off++] = 0;
        vout[off++] = 0;
        vout[off++] = 7; vout[off++] = 5; vout[off++] = 0x83; vout[off++] = 3;
        vout[off++] = 16; vout[off++] = 0; vout[off++] = 9;
        vout[off++] = 9; vout[off++] = 4; vout[off++] = 1; vout[off++] = 0;
        vout[off++] = 0; vout[off++] = 0x0A; vout[off++] = 0; vout[off++] = 0; vout[off++] = 0;
        vout[off++] = 9; vout[off++] = 4; vout[off++] = 1; vout[off++] = 1;
        vout[off++] = 2; vout[off++] = 0x0A; vout[off++] = 0; vout[off++] = 0; vout[off++] = 0;
        vout[off++] = 7; vout[off++] = 5; vout[off++] = 0x01; vout[off++] = 2;
        vout[off++] = (uint8_t)(ruby_eps[1].mps & 0xffu);
        vout[off++] = (uint8_t)((ruby_eps[1].mps >> 8) & 0xffu);
        vout[off++] = 0;
        vout[off++] = 7; vout[off++] = 5; vout[off++] = 0x81; vout[off++] = 2;
        vout[off++] = (uint8_t)(ruby_eps[3].mps & 0xffu);
        vout[off++] = (uint8_t)((ruby_eps[3].mps >> 8) & 0xffu);
        vout[off++] = 0;
        vout[2] = (uint8_t)(off & 0xffu);
        vout[3] = (uint8_t)((off >> 8) & 0xffu);
        return off;
    }
    if (ruby_enum_profile == 1 || ruby_enum_profile == 2) {
        /* 0225 CDC-ACM full 75B: Config(9)+IAD(8)+Iface0(9)+CDC(19)+EP83(7)+Iface1(9)+EP01(7)+EP81(7) */
        vout[off++] = 9; vout[off++] = 2; vout[off++] = 0; vout[off++] = 0;
        vout[off++] = 2; vout[off++] = 1; vout[off++] = 0; vout[off++] = 0x80; vout[off++] = 50;
        /* IAD: Interface Association Descriptor (8B) */
        vout[off++] = 8; vout[off++] = 0x0B; vout[off++] = 0; vout[off++] = 2;
        vout[off++] = 0x02; vout[off++] = 0x02; vout[off++] = 0x00; vout[off++] = 0;
        /* Iface0 Comm (0x02) */
        vout[off++] = 9; vout[off++] = 4; vout[off++] = 0; vout[off++] = 0;
        vout[off++] = 1; vout[off++] = 0x02; vout[off++] = 0; vout[off++] = 0; vout[off++] = 0;
        /* CDC Header functional (5B) */
        vout[off++] = 5; vout[off++] = 0x24; vout[off++] = 0x00; vout[off++] = 0x10; vout[off++] = 0x01;
        /* CDC Call Management (5B) */
        vout[off++] = 5; vout[off++] = 0x24; vout[off++] = 0x01; vout[off++] = 0x00; vout[off++] = 1;
        /* CDC ACM (4B) bmCapabilities=0x06 (self-powered etc) */
        vout[off++] = 4; vout[off++] = 0x24; vout[off++] = 0x02; vout[off++] = 0x06;
        /* CDC Union (5B) master=0 slave=1 */
        vout[off++] = 5; vout[off++] = 0x24; vout[off++] = 0x06; vout[off++] = 0; vout[off++] = 1;
        /* EP 0x83 Interrupt IN */
        vout[off++] = 7; vout[off++] = 5; vout[off++] = 0x83; vout[off++] = 3;
        vout[off++] = 16; vout[off++] = 0; vout[off++] = 16;
        /* Iface1 Data (0x0A) */
        vout[off++] = 9; vout[off++] = 4; vout[off++] = 1; vout[off++] = 0;
        vout[off++] = 2; vout[off++] = 0x0A; vout[off++] = 0; vout[off++] = 0; vout[off++] = 0;
        vout[off++] = 7; vout[off++] = 5; vout[off++] = 0x01; vout[off++] = 2;
        /* 0264: the ACM descriptor must follow ruby_eps like the vendor path;
         * 0262 changed the endpoint table but left this literal at 64. */
        vout[off++] = (uint8_t)(ruby_eps[1].mps & 0xffu);
        vout[off++] = (uint8_t)((ruby_eps[1].mps >> 8) & 0xffu);
        vout[off++] = 0;
        vout[off++] = 7; vout[off++] = 5; vout[off++] = 0x81; vout[off++] = 2;
        vout[off++] = (uint8_t)(ruby_eps[3].mps & 0xffu);
        vout[off++] = (uint8_t)((ruby_eps[3].mps >> 8) & 0xffu);
        vout[off++] = 0;
        if (ruby_enum_profile == 2 && ruby_winusb_mode != 0) {
            /* 0332: vendor debug interface #2 (control-only) for MS OS 2.0.
             * The CDC data pair 0x01/0x81 and the rescue lane stay put. */
            vout[off++] = 9; vout[off++] = 4; vout[off++] = RUBY_VENDOR_IFACE_P2;
            vout[off++] = 0; vout[off++] = 0; vout[off++] = 0xFF;
            vout[off++] = 0; vout[off++] = 0; vout[off++] = 0;
        }
        vout[2] = (uint8_t)(off & 0xffu);
        vout[3] = (uint8_t)((off >> 8) & 0xffu);
        return off;
    }
    /* Vendor (default) */
    vout[off++] = 9; vout[off++] = 2; vout[off++] = 0; vout[off++] = 0;
    vout[off++] = 1; vout[off++] = 1; vout[off++] = 0; vout[off++] = 0x80; vout[off++] = 50;
    vout[off++] = 9; vout[off++] = 4; vout[off++] = 0; vout[off++] = 0;
    vout[off++] = n_eps_total; vout[off++] = 0xFF; vout[off++] = 0; vout[off++] = 0; vout[off++] = 0;
    for (i = 0; i < RUBY_EP_MAX; i++) {
        if (!ruby_eps[i].valid || ruby_eps[i].addr == 0x00)
            continue;
        vout[off++] = 7; vout[off++] = 5; vout[off++] = ruby_eps[i].addr;
        vout[off++] = ruby_eps[i].type;
        vout[off++] = (uint8_t)(ruby_eps[i].mps & 0xffu);
        vout[off++] = (uint8_t)((ruby_eps[i].mps >> 8) & 0xffu);
        vout[off++] = ruby_eps[i].interval;
    }
    vout[2] = (uint8_t)(off & 0xffu);
    vout[3] = (uint8_t)((off >> 8) & 0xffu);
    return off;
}

void
ruby_ep0_set_maxpacket(vm_offset_t mac)
{
    uint32_t v = ruby_rd32(mac, EP0CSR_OFF);

    v &= ~EP0_MAXPKTSZ_MSK;
    v |= 64;
    v &= EP0_W1C_BITS;
    ruby_wr32(mac, EP0CSR_OFF, v);
}

/*
 * EP0 data stage context.  A control-IN response can span several 64-byte
 * packets; the source buffer may be on the handler's stack, so copy it
 * first and keep the state machine's buffer independent of the caller.
 */
static uint8_t ruby_ep0_txbuf[RUBY_EP0_TXBUF];
uint32_t ruby_ep0_tx_total;
uint32_t ruby_ep0_tx_sent;
uint32_t ruby_ep0_tx_pending;
uint32_t ruby_ep0_tx_waits;
uint32_t ruby_ep0_fifo_waits;
uint32_t ruby_ep0_fifo_blocked;

uint32_t ruby_ep0_setups;
uint32_t ruby_ep0_short;
uint32_t ruby_ep0_long;
uint32_t ruby_ep0_txpkts;
uint32_t ruby_ep0_dataends;
uint32_t ruby_ep0_sentstalls;
uint32_t ruby_ep0_rewinds;
uint32_t ruby_bus_resets;

void
ruby_ep0_write_fifo(vm_offset_t mac, const uint8_t *src, uint32_t len)
{
    uint32_t i = 0;

    while (i + 4 <= len) {
        uint32_t w = (uint32_t)src[i] |
            ((uint32_t)src[i + 1] << 8) |
            ((uint32_t)src[i + 2] << 16) |
            ((uint32_t)src[i + 3] << 24);
        ruby_wr32(mac, FIFO0_OFF, w);
        i += 4;
    }
    if (i + 2 <= len) {
        uint16_t w = (uint16_t)src[i] | ((uint16_t)src[i + 1] << 8);

        ruby_wr16(mac, FIFO0_OFF, w);
        i += 2;
    }
    if (i < len)
        *(volatile uint8_t *)(mac + FIFO0_OFF) = src[i];
}

/*
 * 0147: U3D_FIFO0 is a 32-bit port.  Reading it byte-by-byte returns the
 * same lane repeatedly; vendor ep0_read_fifo() reads words and one final
 * word for the 1..3 byte tail.  Use the same order for the 0x2E line.
 */
void
ruby_ep0_read_fifo_bytes(vm_offset_t mac, uint8_t *dst, uint32_t len)
{
    uint32_t i = 0;

    while (i + 4 <= len) {
        uint32_t w = ruby_rd32(mac, FIFO0_OFF);

        dst[i++] = (uint8_t)(w & 0xffu);
        dst[i++] = (uint8_t)((w >> 8) & 0xffu);
        dst[i++] = (uint8_t)((w >> 16) & 0xffu);
        dst[i++] = (uint8_t)((w >> 24) & 0xffu);
    }
    if (i < len) {
        uint32_t w = ruby_rd32(mac, FIFO0_OFF);

        while (i < len) {
            dst[i++] = (uint8_t)(w & 0xffu);
            w >>= 8;
        }
    }
}

void
ruby_ep0_drain_fifo(vm_offset_t mac, uint32_t len)
{
    uint32_t i = 0;

    while (i + 4 <= len) {
        (void)ruby_rd32(mac, FIFO0_OFF);
        i += 4;
    }
    if (i < len)
        (void)ruby_rd32(mac, FIFO0_OFF);
}

/*
 * Advance a pending IN data stage by one hardware action: load the next
 * packet, or write DATAEND after the last one.
 *
 * strict=1 runs inline, right after a packet was loaded.  It waits for the
 * condition the vendor ISR tests before it loads another packet -- TXPKTRDY
 * clear (the SIE took the packet) and EP0_FIFOFULL clear (the FIFO has room
 * again) -- for RUBY_EP0_SPINS x 10 us, then gives up: no STALL, the stage
 * stays pending.
 *
 * DATAEND is written only by the tick path.  Writing it inline right after
 * the last packet was taken is the one difference 0113c introduced against
 * the enumerating 0113b, and with it the device stopped enumerating: the
 * host answered every GET_DESCRIPTOR with a port reset even though the
 * driver had loaded the full response and written DATAEND.
 *
 * strict=0 is the 1 ms service tick, kept at the 0113b rule that TXPKTRDY
 * clear alone is enough.  So the strict test can only ever cost a tick, it
 * can never strand a transfer that the old path would have finished.
 *
 * Returns 1 when the hardware was touched, 0 when the caller should wait.
 */
int
ruby_ep0_tx_step(vm_offset_t mac, uint32_t t, int strict)
{
    uint32_t csr, n, i;

    if (!ruby_ep0_tx_pending)
        return 0;

    for (i = 0;; i++) {
        csr = ruby_rd32(mac, EP0CSR_OFF);
        if (!(csr & EP0_TXPKTRDY))
            break;
        if (!strict || i >= RUBY_EP0_SPINS) {
            if (strict)
                ruby_ep0_tx_waits++;
            return 0;
        }
        delay(RUBY_EP0_SPIN_US);
    }

    if (ruby_ep0_tx_sent < ruby_ep0_tx_total) {
        if (strict && (csr & EP0_FIFOFULL)) {
            ruby_ep0_fifo_blocked++;
            return 0;
        }
        n = ruby_ep0_tx_total - ruby_ep0_tx_sent;
        if (n > 64)
            n = 64;
        ruby_ep0_write_fifo(mac, ruby_ep0_txbuf + ruby_ep0_tx_sent, n);
        csr = ruby_rd32(mac, EP0CSR_OFF) & EP0_W1C_BITS;
        ruby_wr32(mac, EP0CSR_OFF, csr | EP0_TXPKTRDY);
        ruby_ep0_tx_sent += n;
        ruby_ep0_txpkts++;
        return 1;
    }
    /* Last packet is out; leave DATAEND to the service tick (0113b timing). */
    if (strict)
        return 0;
    /*
     * On this IP EP0_FIFOFULL remains set until DATAEND is written
     * (0105/0107 finding).  Gating DATAEND on it deadlocks short and
     * multi-packet transfers, so count it and terminate anyway.
     */
    if (csr & EP0_FIFOFULL)
        ruby_ep0_fifo_waits++;
    csr = ruby_rd32(mac, EP0CSR_OFF) & EP0_W1C_BITS;
    ruby_wr32(mac, EP0CSR_OFF, csr | EP0_DATAEND);
    ruby_ep0_tx_pending = 0;
    ruby_ep0_dataends++;
    ruby_trace(t, RUBY_TR_SEND, 0, ruby_ep0_tx_total, 0,
        ruby_ep0_tx_sent);
    return 1;
}

void
ruby_ep0_tx_pump(vm_offset_t mac, uint32_t t)
{
    while (ruby_ep0_tx_step(mac, t, 1))
        ;
}

void
ruby_ep0_ack(vm_offset_t mac, uint32_t t, uint16_t key, uint32_t wlen)
{
    uint32_t csr;

    /*
     * The host sends SET_ADDRESS as soon as it has the device descriptor,
     * so this ACK can land while the previous descriptor is still in the TX
     * FIFO.  Writing the status stage into a full FIFO made the host's
     * xHCI Address Device command fail with a transaction error, and the
     * host then reset the port and enumerated again.
     *
     * No wait here: both the vendor driver and the bare-metal probe write
     * the status stage straight away.  The 50 ms and 2 ms waits that were
     * tried in between only moved the failure from one host path to the
     * other.  The trace reports the CSR so the state is visible.
     */
    csr = ruby_rd32(mac, EP0CSR_OFF) & EP0_W1C_BITS;
    csr |= EP0_SETUPPKTRDY | EP0_DATAEND;
    ruby_wr32(mac, EP0CSR_OFF, csr);
    ruby_trace(t, RUBY_TR_ACK, key, csr, wlen, 0);
}

void
ruby_ep0_stall(vm_offset_t mac, uint32_t t, uint16_t key, uint32_t wlen)
{
    uint32_t csr = ruby_rd32(mac, EP0CSR_OFF) & EP0_W1C_BITS;

    csr |= EP0_SENDSTALL;
    if (wlen == 0)
        csr |= EP0_SETUPPKTRDY;
    ruby_wr32(mac, EP0CSR_OFF, csr);
    ruby_trace(t, RUBY_TR_STALL, key, csr, wlen, 0);
}

void
ruby_ep0_send(vm_offset_t mac, uint32_t t, uint16_t key, const uint8_t *data,
    uint32_t len, uint32_t wlen)
{
    uint32_t total = len < wlen ? len : wlen;
    uint32_t csr, n, i;

    if (wlen == 0) {
        ruby_ep0_ack(mac, t, key, wlen);
        return;
    }
    if (total > sizeof(ruby_ep0_txbuf))
        total = sizeof(ruby_ep0_txbuf);
    for (i = 0; i < total; i++)
        ruby_ep0_txbuf[i] = data[i];

    ruby_ep0_tx_total = total;
    ruby_ep0_tx_sent = 0;
    ruby_ep0_tx_waits = 0;
    ruby_ep0_fifo_waits = 0;
    ruby_ep0_fifo_blocked = 0;

    csr = ruby_rd32(mac, EP0CSR_OFF) & EP0_W1C_BITS;
    csr |= EP0_SETUPPKTRDY | EP0_DPHTX;
    ruby_wr32(mac, EP0CSR_OFF, csr);

    if (!total) {
        ruby_ep0_tx_pending = 0;
        ruby_wr32(mac, EP0CSR_OFF, csr | EP0_DATAEND);
        ruby_ep0_dataends++;
        return;
    }

    n = total > 64 ? 64 : total;
    ruby_ep0_write_fifo(mac, ruby_ep0_txbuf, n);
    csr = ruby_rd32(mac, EP0CSR_OFF) & EP0_W1C_BITS;
    ruby_wr32(mac, EP0CSR_OFF, csr | EP0_TXPKTRDY);
    ruby_ep0_tx_sent = n;
    ruby_ep0_tx_pending = 1;
    ruby_ep0_txpkts++;
    ruby_trace(t, RUBY_TR_SEND, key, total, wlen, n);

    /*
     * Advance only when another packet follows: a single-packet response
     * keeps the exact 0113b timing (load here, DATAEND on the next tick).
     * Vendor writes the next packet from the context that saw the
     * TXPKTRDY-clear event; leaving it to the service tick costs a tick
     * per packet.
     */
    if (total > n)
        ruby_ep0_tx_pump(mac, t);
}

/*
 * Resume a pending IN data stage from the service tick: one step, using the
 * 0113b rule that TXPKTRDY clear alone is enough.  A new SETUP aborts the
 * stage (see ruby_ep0_service); no STALL here.
 */
void
ruby_ep0_tx_service(vm_offset_t mac, uint32_t t)
{
    ruby_ep0_tx_step(mac, t, 0);
}


/* ---- 0332: BOS + MS OS 2.0 (Vendor debug interface only, gated) ---- */
#define RUBY_BOS_LEN 40u
#define RUBY_MSOS_MAX 192u
static uint8_t ruby_bos_desc[RUBY_BOS_LEN];
static uint8_t ruby_msos_desc[RUBY_MSOS_MAX];
static uint32_t ruby_msos_len;
static int ruby_0332_iface = -2;   /* -2 unbuilt, -1 none, >=0 vendor iface */

extern int ruby_winusb_mode;
extern volatile int ruby_usb_suspended;

static int
ruby_0332_vendor_iface(void)
{
    if (ruby_winusb_mode == 0)
        return -1;
    if (ruby_enum_profile == 0)
        return 0;
    if (ruby_enum_profile == 2)
        return RUBY_VENDOR_IFACE_P2;
    return -1;
}

static int
ruby_0332_bos_on(void)
{
    /* mode 3 serves BOS for host-side inspection without advertising
     * bcdUSB 2.01, so Windows ignores it and enumeration stays safe. */
    return ruby_winusb_mode == 1 || ruby_winusb_mode == 2 ||
        ruby_winusb_mode == 3;
}

static int
ruby_0332_msos_on(void)
{
    return ruby_winusb_mode == 1 || ruby_winusb_mode == 3;
}

static void
ruby_0332_build(void)
{
    uint32_t o = 0, total, subset, func, iface, reglen;
    volatile uint8_t *v;
    uint16_t w;
    const char *name = "DeviceInterfaceGUIDs";
    const char *guid = "{2C4FFB48-B39B-4E6E-9D4B-6B0E7C9C0E35}";
    uint32_t nlen = 0, glen = 0, i;

    if (ruby_0332_iface != -2)
        return;
    iface = (uint32_t)ruby_0332_vendor_iface();
    ruby_0332_iface = (int)iface;
    if ((int)iface < 0)
        return;

    /* BOS: header(5) + USB2 extension(7) + platform capability(28) */
    v = ruby_bos_desc;
    v[0] = 5; v[1] = 0x0F; v[2] = RUBY_BOS_LEN; v[3] = 0; v[4] = 2;
    v[5] = 7; v[6] = 0x10; v[7] = 0x02; v[8] = 0; v[9] = 0; v[10] = 0; v[11] = 0;
    v[12] = 28; v[13] = 0x10; v[14] = 0x05; v[15] = 0;
    {
        static const uint8_t uuid[16] = {
            0xDF, 0x60, 0xDD, 0xD8, 0x89, 0x45, 0xC7, 0x4C,
            0x9C, 0xD2, 0x65, 0x9D, 0x9E, 0x64, 0x8A, 0x9F
        };

        for (i = 0; i < 16; i++)
            v[16 + i] = uuid[i];
    }
    v[32] = 0x00; v[33] = 0x00; v[34] = 0x03; v[35] = 0x06;
    /* 36-39 (set length / vendor code / alt enum) are filled after the
     * MS OS descriptor set is built. */
    v[36] = 0; v[37] = 0; v[38] = 0; v[39] = 0;

    while (name[nlen])
        nlen++;
    while (guid[glen])
        glen++;
    reglen = 8u + 2u * (nlen + 1u) + 2u + 2u * (glen + 2u);
    func = 8u + 20u + reglen;
    subset = 8u + func;
    total = 10u + subset;
    if (total > RUBY_MSOS_MAX) {
        printf("RUBY 0332: msos overflow %u ", total);
        ruby_0332_iface = -1;
        return;
    }
    v = ruby_msos_desc;
    v[o++] = 10; v[o++] = 0x00;             /* wLength */
    v[o++] = 0x00; v[o++] = 0x00;           /* SET_HEADER */
    v[o++] = 0x00; v[o++] = 0x00; v[o++] = 0x03; v[o++] = 0x06;
    v[o++] = (uint8_t)(total & 0xffu); v[o++] = (uint8_t)(total >> 8);
    v[o++] = 8; v[o++] = 0x00;              /* wLength */
    v[o++] = 0x01; v[o++] = 0x00;           /* CONFIG_SUBSET */
    v[o++] = 1; v[o++] = 0;                 /* configuration value 1 */
    v[o++] = (uint8_t)(subset & 0xffu); v[o++] = (uint8_t)(subset >> 8);
    v[o++] = 8; v[o++] = 0x00;              /* wLength */
    v[o++] = 0x02; v[o++] = 0x00;           /* FUNCTION_SUBSET */
    v[o++] = (uint8_t)iface; v[o++] = 0;    /* bFirstInterface */
    v[o++] = (uint8_t)(func & 0xffu); v[o++] = (uint8_t)(func >> 8);
    v[o++] = 20; v[o++] = 0x00;             /* wLength */
    v[o++] = 0x03; v[o++] = 0x00;           /* COMPATIBLE_ID */
    v[o++] = 0x57; v[o++] = 0x49; v[o++] = 0x4E; v[o++] = 0x55;
    v[o++] = 0x53; v[o++] = 0x42; v[o++] = 0; v[o++] = 0;
    for (i = 0; i < 8; i++)
        v[o++] = 0;
    v[o++] = (uint8_t)(reglen & 0xffu); v[o++] = (uint8_t)(reglen >> 8);
    v[o++] = 0x04; v[o++] = 0x00;           /* REG_PROPERTY */
    v[o++] = 0x07; v[o++] = 0x00;           /* REG_MULTI_SZ */
    w = (uint16_t)(2u * (nlen + 1u));
    v[o++] = (uint8_t)(w & 0xffu); v[o++] = (uint8_t)(w >> 8);
    for (i = 0; i < nlen; i++) {
        v[o++] = (uint8_t)name[i];
        v[o++] = 0;
    }
    v[o++] = 0; v[o++] = 0;
    w = (uint16_t)(2u * (glen + 2u));
    v[o++] = (uint8_t)(w & 0xffu); v[o++] = (uint8_t)(w >> 8);
    for (i = 0; i < glen; i++) {
        v[o++] = (uint8_t)guid[i];
        v[o++] = 0;
    }
    v[o++] = 0; v[o++] = 0;
    v[o++] = 0; v[o++] = 0;
    ruby_msos_len = o;
    ruby_bos_desc[36] = (uint8_t)(ruby_msos_len & 0xffu);
    ruby_bos_desc[37] = (uint8_t)(ruby_msos_len >> 8);
    ruby_bos_desc[38] = 0x01;               /* bMS_VendorCode */
    ruby_bos_desc[39] = 0x00;               /* bAltEnumCode */
    printf("RUBY 0332: bos=%u msos=%u iface=%u reglen=%u rescue ep=01/81 kept ",
        RUBY_BOS_LEN, ruby_msos_len, iface, reglen);
}


/* 0332: USB 2.01 hosts ask for the device qualifier and the other-speed
 * configuration; stall at 2.00 was tolerated, at 2.01 it aborts the
 * enumeration with "invalid configuration descriptor".  Serve a HS-only
 * qualifier (one other-speed configuration) and an FS-clamped copy. */
static uint8_t ruby_qual_desc[10];
static uint8_t ruby_other_cfg[96];
static uint32_t ruby_other_len;
static int ruby_0332_qual_ready;

static void
ruby_0332_build_qual(void)
{
    if (ruby_0332_qual_ready)
        return;
    ruby_0332_qual_ready = 1;
    ruby_qual_desc[0] = 10;
    ruby_qual_desc[1] = 0x06;
    ruby_qual_desc[2] = 0x00;
    ruby_qual_desc[3] = 0x02;
    ruby_qual_desc[4] = ruby_dev_desc[4];
    ruby_qual_desc[5] = ruby_dev_desc[5];
    ruby_qual_desc[6] = ruby_dev_desc[6];
    ruby_qual_desc[7] = 64;
    ruby_qual_desc[8] = 1;
    ruby_qual_desc[9] = 0;

    ruby_other_len = ruby_build_cfg_desc(ruby_other_cfg);
    if (ruby_other_len >= 2)
        ruby_other_cfg[1] = 0x07;
    {
        uint32_t off = 9;

        while (off + 2 <= ruby_other_len) {
            uint8_t len = ruby_other_cfg[off];

            if (len < 2)
                break;
            if (ruby_other_cfg[off + 1] == 0x05 && off + 6 <= ruby_other_len) {
                uint16_t mps = (uint16_t)(ruby_other_cfg[off + 4] |
                    (ruby_other_cfg[off + 5] << 8));

                if (mps > 64) {
                    ruby_other_cfg[off + 4] = 64;
                    ruby_other_cfg[off + 5] = 0;
                }
            }
            off += len;
        }
    }
    printf("RUBY 0332: qual=10 other_cfg=%u ", ruby_other_len);
}

/* ---- 0332i: MS OS 1.0 (bcdUSB 2.00, WCID) ---- */
#define RUBY_MS10_COMPAT_LEN 40u
#define RUBY_MS10_PROPS_MAX 192u
static uint8_t ruby_ms10_compat[RUBY_MS10_COMPAT_LEN];
static uint8_t ruby_ms10_props[RUBY_MS10_PROPS_MAX];
static uint32_t ruby_ms10_props_len;
static int ruby_ms10_iface = -2;   /* -2 unbuilt, -1 none, >=0 vendor iface */

static int
ruby_ms10_on(void)
{
    return ruby_winusb_mode == 4;
}

static void
ruby_ms10_build(void)
{
    const char *name = "DeviceInterfaceGUIDs";
    const char *guid = "{2C4FFB48-B39B-4E6E-9D4B-6B0E7C9C0E35}";
    uint32_t nlen = 0, glen = 0, i, off, prop, dn, total;
    uint8_t *v;

    if (ruby_ms10_iface != -2)
        return;
    ruby_ms10_iface = ruby_0332_vendor_iface();
    if (ruby_ms10_iface < 0)
        return;
    while (name[nlen])
        nlen++;
    while (guid[glen])
        glen++;

    /* Extended Compat ID: header 16 B + one function section 24 B. */
    v = ruby_ms10_compat;
    v[0] = RUBY_MS10_COMPAT_LEN; v[1] = 0; v[2] = 0; v[3] = 0;
    v[4] = 0x00; v[5] = 0x01;               /* bcdVersion 1.00 */
    v[6] = 0x04; v[7] = 0x00;               /* wIndex 4 */
    v[8] = 1;                               /* bCount */
    for (i = 9; i < 16; i++)
        v[i] = 0;
    v[16] = (uint8_t)ruby_ms10_iface;       /* bFirstInterface */
    v[17] = 0;
    v[18] = 'W'; v[19] = 'I'; v[20] = 'N'; v[21] = 'U';
    v[22] = 'S'; v[23] = 'B'; v[24] = 0; v[25] = 0;
    for (i = 26; i < RUBY_MS10_COMPAT_LEN; i++)
        v[i] = 0;

    /* Extended Properties: header 16 B + one REG_MULTI_SZ property. */
    dn = 2u * (glen + 2u);                  /* GUID + two nulls */
    prop = 4u + 4u + 2u + 2u * (nlen + 1u) + 4u + dn;
    total = 16u + prop;
    if (total > sizeof(ruby_ms10_props)) {
        printf("RUBY MS10: props overflow %u ", total);
        ruby_ms10_iface = -1;
        return;
    }
    v = ruby_ms10_props;
    off = 0;
    v[off++] = (uint8_t)(total & 0xffu);
    v[off++] = (uint8_t)((total >> 8) & 0xffu);
    v[off++] = (uint8_t)((total >> 16) & 0xffu);
    v[off++] = (uint8_t)((total >> 24) & 0xffu);
    v[off++] = 0x00; v[off++] = 0x01;       /* bcdVersion 1.00 */
    v[off++] = 0x05; v[off++] = 0x00;       /* wIndex 5 */
    v[off++] = 1;                           /* wCount */
    for (i = 0; i < 7; i++)
        v[off++] = 0;
    v[off++] = (uint8_t)(prop & 0xffu);
    v[off++] = (uint8_t)((prop >> 8) & 0xffu);
    v[off++] = (uint8_t)((prop >> 16) & 0xffu);
    v[off++] = (uint8_t)((prop >> 24) & 0xffu);
    v[off++] = 0x07; v[off++] = 0;          /* REG_MULTI_SZ */
    v[off++] = 0; v[off++] = 0;
    v[off++] = (uint8_t)((2u * (nlen + 1u)) & 0xffu);
    v[off++] = (uint8_t)((2u * (nlen + 1u)) >> 8);
    for (i = 0; i < nlen; i++) {
        v[off++] = (uint8_t)name[i];
        v[off++] = 0;
    }
    v[off++] = 0; v[off++] = 0;
    v[off++] = (uint8_t)(dn & 0xffu);
    v[off++] = (uint8_t)((dn >> 8) & 0xffu);
    v[off++] = (uint8_t)((dn >> 16) & 0xffu);
    v[off++] = (uint8_t)((dn >> 24) & 0xffu);
    for (i = 0; i < glen; i++) {
        v[off++] = (uint8_t)guid[i];
        v[off++] = 0;
    }
    v[off++] = 0; v[off++] = 0;
    v[off++] = 0; v[off++] = 0;
    ruby_ms10_props_len = off;
    if (off != total) {
        printf("RUBY MS10: props len %u != %u ", off, total);
        ruby_ms10_iface = -1;
        return;
    }
    printf("RUBY MS10: iface=%u compat=%u props=%u bcddev=%02x%02x ",
        (unsigned)ruby_ms10_iface, RUBY_MS10_COMPAT_LEN,
        ruby_ms10_props_len, ruby_dev_desc[13], ruby_dev_desc[12]);
}

static void
ruby_ep0_ms10(vm_offset_t mac, uint32_t t, uint32_t index, uint32_t wlen)
{
    if (!ruby_ms10_on()) {
        ruby_ep0_stall(mac, t, 0xc010, wlen);
        return;
    }
    ruby_ms10_build();
    if (ruby_ms10_iface < 0) {
        ruby_ep0_stall(mac, t, 0xc010, wlen);
        return;
    }
    if (index == 4)
        ruby_ep0_send(mac, t, 0xc010, ruby_ms10_compat,
            RUBY_MS10_COMPAT_LEN, wlen);
    else if (index == 5)
        ruby_ep0_send(mac, t, 0xc010, ruby_ms10_props,
            ruby_ms10_props_len, wlen);
    else
        ruby_ep0_stall(mac, t, 0xc010, wlen);
}

static void
ruby_ep0_0332_msos(vm_offset_t mac, uint32_t t, uint32_t wlen)
{
    static uint32_t msos_reqs;

    if (!ruby_0332_msos_on()) {
        ruby_ep0_stall(mac, t, 0xc001, wlen);
        return;
    }
    if (msos_reqs < 8) {
        msos_reqs++;
        printf("RUBY 0332: msos req wlen=%u ", wlen);
    }
    ruby_0332_build();
    if (ruby_0332_iface < 0) {
        ruby_ep0_stall(mac, t, 0xc001, wlen);
        return;
    }
    ruby_ep0_send(mac, t, 0xc001, ruby_msos_desc, ruby_msos_len, wlen);
}

const uint8_t *
ruby_descriptor(uint32_t value, uint32_t *len)
{
    switch (value) {
    case 0x0100:
        *len = sizeof(ruby_dev_desc);
        return ruby_dev_desc;
    case 0x0200:
        /* 0220: rebuilt on demand; vendor never relies on its own stale cache. */
        ruby_cfg_buf_len = ruby_build_cfg_desc(ruby_cfg_buf);
        *len = ruby_cfg_buf_len;
        return ruby_cfg_buf;
    case 0x0600:    /* 0332: device qualifier (BOS modes) */
        if (!ruby_0332_bos_on())
            return NULL;
        ruby_0332_build_qual();
        *len = sizeof(ruby_qual_desc);
        return ruby_qual_desc;
    case 0x0700:    /* 0332: other-speed configuration (FS-clamped) */
        if (!ruby_0332_bos_on())
            return NULL;
        ruby_0332_build_qual();
        *len = ruby_other_len;
        return ruby_other_cfg;
    case 0x0F00:    /* 0332: BOS, gated by rubywinusb=1/2 */
        if (!ruby_0332_bos_on())
            return NULL;
        ruby_0332_build();
        if (ruby_0332_iface < 0)
            return NULL;
        *len = RUBY_BOS_LEN;
        return ruby_bos_desc;
    case 0x03EE:    /* 0332i: MS OS 1.0 OS string (WCID) */
        if (!ruby_ms10_on())
            return NULL;
        *len = sizeof(ruby_str_msft);
        return ruby_str_msft;
    case 0x0300:
        *len = sizeof(ruby_str_lang);
        return ruby_str_lang;
    case 0x0301:
        *len = sizeof(ruby_str_mfg);
        return ruby_str_mfg;
    case 0x0302:
        *len = sizeof(ruby_str_prod);
        return ruby_str_prod;
    case 0x0303:
        *len = sizeof(ruby_str_ser);
        return ruby_str_ser;
    case 0x0304: {  /* ruby ECM iMACAddress: host side 02:00:5E:77:EE:01 */
        static const uint8_t mac_str[26] = {
            26, 3, '0', 0, '2', 0, '0', 0, '0', 0, '5', 0, 'E', 0,
            '7', 0, '7', 0, 'E', 0, 'E', 0, '0', 0, '1', 0
        };
        if (ruby_enum_profile != 3)
            return NULL;
        *len = sizeof(mac_str);
        return mac_str;
    }
    default:
        return NULL;
    }
}

void ruby_ep0_vendor_state(vm_offset_t mac, uint32_t t,
    uint32_t wlen);
void ruby_ep0_vendor_diag(vm_offset_t mac, uint32_t t,
    uint32_t wlen);
void ruby_ep0_vendor_rx(vm_offset_t mac, uint32_t t,
    uint32_t wlen);
void ruby_ep0_vendor_rx_gpd(vm_offset_t mac, uint32_t t,
    uint32_t wlen);
void ruby_ep0_vendor_rx_reset(vm_offset_t mac, uint32_t t,
    uint32_t wlen);
void ruby_ep0_vendor_ep0_diag(vm_offset_t mac, uint32_t t,
    uint32_t wlen);
void ruby_ep0_vendor_ep0_bulk(vm_offset_t mac, uint32_t t,
    uint32_t wlen);
void ruby_ep0_vendor_txprobe(vm_offset_t mac, uint32_t t,
    uint32_t wlen);
void ruby_ep0_vendor_audit(vm_offset_t mac, uint32_t t,
    uint32_t wlen);
void ruby_ep0_vendor_log_info(vm_offset_t mac, uint32_t t,
    uint32_t wlen);
void ruby_ep0_vendor_log(vm_offset_t mac, uint32_t t, uint32_t value,
    uint32_t index, uint32_t wlen);
void ruby_ep0_vendor_probe_read(vm_offset_t mac, uint32_t t,
    uint32_t value, uint32_t index, uint32_t wlen);
void ruby_ep0_vendor_probe_write(vm_offset_t mac, uint32_t t,
    uint32_t value, uint32_t index, uint32_t wlen);
void ruby_ep0_vendor_cmd(vm_offset_t mac, uint32_t t,
    uint32_t value, uint32_t index, uint32_t wlen);
void ruby_cmd_submit(uint32_t seq, const char *line);
void ruby_cmd_tick(vm_offset_t mac);
void ruby_ep2_status_poll(vm_offset_t mac);
void
ruby_config_eps(vm_offset_t mac)
{
    if (ruby_ep2log_on || ruby_echo_en)
        ruby_ep2_config(mac);
    ruby_ep2_rx_config(mac);
    if (ruby_acm_cmd) {
        ruby_wr32(mac, TX3CSR0_OFF, 16u);
        ruby_wr32(mac, TX3CSR1_OFF, 2u << 8);
        ruby_wr32(mac, TX3CSR2_OFF, (0x60 >> 4) | (4u << 16));
    }
}
int ruby_usb_reset_check(vm_offset_t mac);
void ruby_usb_attach_poll(vm_offset_t mac, vm_offset_t ippc);
void ruby_usb_reattach(vm_offset_t mac, vm_offset_t phy);
void ruby_usb_reattach_owned(vm_offset_t mac, vm_offset_t phy);
void ruby_usb_heartbeat(vm_offset_t mac, vm_offset_t ippc);
/* 0196: IRQ service entry points (RubyUSBIntService, INTID160). */
int ruby_usb_irq_pass(void);
void ruby_usb_irq_service_work(void);
void ruby_usb_reattach_impl(void);
extern int ruby_usb_irq_prepare(void);
extern int ruby_usb_irq_activate(void);
extern int ruby_usb_irq_kick(void);
/* 0197: G7 primary-pass occupancy sampler (RubyUSBIntService irqAction). */
void ruby_usb_irq_lat_sample(uint32_t us);
void ruby_ep2_tick_assist(vm_offset_t mac);

void
ruby_ep0_standard(vm_offset_t mac, uint32_t t, uint8_t type, uint8_t req,
    uint32_t value, uint32_t index, uint32_t wlen)
{
    uint16_t key = ((uint16_t)type << 8) | req;
    const uint8_t *desc;
    uint32_t desc_len;
    uint8_t byte;
    uint8_t status[2] = { 0, 0 };

    (void)index;

    switch (req) {
    case 6: /* GET_DESCRIPTOR */
        desc = ruby_descriptor(value, &desc_len);
        if (desc == NULL)
            ruby_ep0_stall(mac, t, key, wlen);
        else if (wlen == 0)
            ruby_ep0_ack(mac, t, key, wlen);
        else
            ruby_ep0_send(mac, t, key, desc, desc_len, wlen);
        return;
    case 5: /* SET_ADDRESS */
        if (wlen != 0) {
            ruby_ep0_stall(mac, t, key, wlen);
            return;
        }
        {
            uint32_t v = ruby_rd32(mac, DEVICE_CONF - MTU3_PA);

            v &= ~0x7f000000u;
            v |= (value & 0x7fu) << 24;
            ruby_wr32(mac, DEVICE_CONF - MTU3_PA, v);
            ruby_trace(t, RUBY_TR_ADDR, value & 0x7f, v, 0, 0);
        }
        ruby_ep0_ack(mac, t, key, wlen);
        return;
    case 9: /* SET_CONFIGURATION */
        ruby_seq("CFG_IN", value, ruby_config | (ruby_cfg_seen << 8));
        ruby_config = value & 0xff;
        ruby_cfg_seen = 1;
        ruby_trace(t, RUBY_TR_CFG, ruby_config, 0, 0, 0);
        /* 0290: mode 2 pulses EP_RST before the status ACK, i.e. before the
         * host is told to reset its own IN toggle. */
        if (ruby_cfgrst_mode == 2 && (ruby_ep2log_on || ruby_echo_en) &&
            !ruby_ep_ready) {
            ruby_ep2_eprst_tx(mac);
            ruby_seq("EPRST_PRE", ruby_cfgrst_mode, ruby_cfg_seen);
        }
        /*
         * 0304: vendor composite enables functions/endpoints before the
         * SET_CONFIGURATION status stage.  cfg_pre selects that ordering;
         * default keeps the 0303 ACK-then-config sequence.
         */
        if (ruby_cfg_pre) {
            ruby_config_eps(mac);
            ruby_seq("CFG_PRE", ruby_cfg_pre, ruby_ep_ready);
        }
        ruby_ep0_ack(mac, t, key, wlen);
        ruby_seq("CFG_STATUS", ruby_cfg_pre, ruby_ep_ready);
        if (!ruby_cfg_pre)
            ruby_config_eps(mac);
        return;
    case 8: /* GET_CONFIGURATION */
        byte = ruby_config;
        ruby_ep0_send(mac, t, key, &byte, 1, wlen);
        return;
    case 0: /* GET_STATUS */
        ruby_ep0_send(mac, t, key, status, 2, wlen);
        return;
    case 10: /* GET_INTERFACE */
        byte = (ruby_enum_profile == 3 && index == 1) ? ruby_ecm_alt : 0;
        ruby_ep0_send(mac, t, key, &byte, 1, wlen);
        return;
    case 11: /* SET_INTERFACE */
        if (ruby_enum_profile == 3 && index == 1) {
            ruby_ecm_alt = (uint8_t)(value & 1u);
            printf("RUBY USB: ECM data alt %u\n", ruby_ecm_alt);
            if (ruby_ecm_alt == 1)
                ruby_ecm_link_arm();
        }
        ruby_ep0_ack(mac, t, key, wlen);
        return;
    case 1: /* CLEAR_FEATURE */ {
        uint32_t act = 0;

        /*
         * 0300: one path for the bulk IN halt.  0x81 and 0x82 both take
         * the vendor stall-bit/toggle clear plus the standard QMU queue
         * restart (ruby_tx_halt_clear).  0x01 keeps the verified 0298 RX
         * light clear; 0x02 keeps the RX queue restart.
         */
        if (index == 0x81)
            ruby_clr81_reqs++;
        if (index == 0x01)
            ruby_clr01_reqs++;
        if (wlen == 0 && value == 0) {
            if (index == 0x81 || index == 0x82 ||
                index == ruby_tx_ep_addr) {
                ruby_tx_halt_clear(mac);
                act = 1;
            } else if (index == 0x02)
                ruby_ep2_rx_halt_clear(mac);
            else if (index == 0x01 && ruby_clr01_en)
                ruby_ep2_rx_halt_clear_light(mac);
        }
        if (act)
            ruby_clr81_hits[act]++;
        if (wlen == 0)
            ruby_ep0_ack(mac, t, key, wlen);
        else
            ruby_ep0_stall(mac, t, key, wlen);
        return;
    }
    case 3: /* SET_FEATURE */
        if (wlen == 0)
            ruby_ep0_ack(mac, t, key, wlen);
        else
            ruby_ep0_stall(mac, t, key, wlen);
        return;
    default:
        /* 0223: function-level setup dispatch (vendor class later). */
        for (int fi = 0; fi < ruby_n_funcs; fi++) {
            if (ruby_funcs[fi].setup &&
                ruby_funcs[fi].setup(mac, t, type, req, value, index, wlen) == 0)
                return;
        }
        ruby_ep0_stall(mac, t, key, wlen);
        return;
    }
}

void
ruby_ep0_capture(vm_offset_t mac, uint32_t t)
{
    static uint32_t last_key, last_value, last_len, retry;
    static uint32_t short_run;
    uint32_t count = ruby_rd32(mac, RXCOUNT0_OFF);
    uint32_t csr = ruby_rd32(mac, EP0CSR_OFF);
    uint32_t w0, w1, key;
    uint32_t value, index, len;
    uint8_t st[8];

    /*
     * A SETUP packet is 8 bytes; a short count means the packet is still
     * arriving.  Never STALL here: the vendor ISR logs and returns, P9
     * prints and returns.  A new SETUP or the next poll will re-read it.
     */
    if (count < 8) {
        ruby_ep0_short++;
        if (short_run++ == 0)
            ruby_trace(t, RUBY_TR_NOTE, 1, count, csr, 0);
        return;
    }
    short_run = 0;

    if (count > 8) {
        /* Stale bytes in the FIFO: drop them and let the host retry. */
        for (uint32_t i = 0; i < count; i++)
            (void)ruby_rd8(mac, FIFO0_OFF);
        ruby_ep0_long++;
        ruby_trace(t, RUBY_TR_NOTE, 7, count, csr, 0);
        return;
    }
    ruby_ep0_setups++;

    /*
     * U3D_FIFO0 is a 32-bit data port.  Read both setup words from the
     * same address; reading FIFO0+4 left RXCOUNT0=4 in the P2a trace.
     */
    w0 = ruby_rd32(mac, FIFO0_OFF);
    w1 = ruby_rd32(mac, FIFO0_OFF);
    ruby_trace(t, RUBY_TR_RAW, 0, w0, w1, ruby_rd32(mac, RXCOUNT0_OFF));
    st[0] = w0;
    st[1] = w0 >> 8;
    st[2] = w0 >> 16;
    st[3] = w0 >> 24;
    st[4] = w1;
    st[5] = w1 >> 8;
    st[6] = w1 >> 16;
    st[7] = w1 >> 24;

    value = st[2] | (st[3] << 8);
    index = st[4] | (st[5] << 8);
    len = st[6] | (st[7] << 8);
    key = ((uint32_t)st[0] << 8) | st[1];

    if (key == last_key && value == last_value && len == last_len) {
        retry++;
    } else {
        retry = 1;
        last_key = key;
        last_value = value;
        last_len = len;
    }
    if (retry == 1 || (retry & 0xf) == 0)
        ruby_trace(t, RUBY_TR_SETUP, key, (value << 16) | index, len, retry);

    if ((st[0] & 0x60) == 0)
        ruby_ep0_standard(mac, t, st[0], st[1], value, index, len);
    else if ((st[0] == 0xc0 || st[0] == 0xc1) && st[1] == 0x01 &&
        ruby_winusb_mode == 4 && (index == 4 || index == 5))
        ruby_ep0_ms10(mac, t, index, len);
    else if ((st[0] == 0xc0 || st[0] == 0xc1) && st[1] == 0x01 &&
        (index == 7 || index == 0))
        ruby_ep0_0332_msos(mac, t, len);
    else if (st[0] == 0xc0 && st[1] == 0x21)
        ruby_ep0_vendor_state(mac, t, len);
    else if (st[0] == 0xc0 && st[1] == 0x22)
        ruby_ep0_vendor_diag(mac, t, len);
    else if (st[0] == 0xc0 && st[1] == 0x23)
        ruby_ep0_vendor_rx(mac, t, len);
    else if (st[0] == 0xc0 && st[1] == 0x24)
        ruby_ep0_vendor_rx_gpd(mac, t, len);
    else if (st[0] == 0xc0 && st[1] == 0x26)
        ruby_ep0_vendor_rx_reset(mac, t, len);
    else if (st[0] == 0xc0 && st[1] == 0x27)
        ruby_ep0_vendor_ep0_diag(mac, t, len);
    else if (st[0] == 0xc0 && st[1] == 0x28)
        ruby_ep0_vendor_ep0_bulk(mac, t, len);
    else if (st[0] == 0xc0 && st[1] == 0x29)
        ruby_ep0_vendor_txprobe(mac, t, len);
    else if (st[0] == 0xc0 && st[1] == 0x30)
        ruby_ep0_vendor_audit(mac, t, len);
    else if (st[0] == 0xc0 && st[1] == 0x31 && ruby_ep_test_on)
        ruby_ep_test_vendor_read(mac, t, len);
    else if (st[0] == 0xc0 && st[1] == 0x2a)
        ruby_ep0_vendor_log(mac, t, value, index, len);
    else if (st[0] == 0xc0 && st[1] == 0x2b)
        ruby_ep0_vendor_log_info(mac, t, len);
    else if (st[0] == 0xc0 && st[1] == 0x2c)
        ruby_ep0_vendor_probe_read(mac, t, value, index, len);
    else if (st[0] == 0x40 && st[1] == 0x2d)
        ruby_ep0_vendor_probe_write(mac, t, value, index, len);
    else if (st[0] == 0x40 && st[1] == 0x2e)
        ruby_ep0_vendor_cmd(mac, t, value, index, len);
    else if (st[0] == 0x21 && st[1] == 0x20) {
        /* 0230: ACK the SETUP without DATAEND so the 7B OUT data stage can
         * arrive -- same 0131b rule as vendor probe_write/cmd.  Without it
         * the host stalls the transfer before ruby_ep0_service() sees
         * EP0_RXPKTRDY (0229 left the setup unacknowledged: SetCommState
         * ended in USBD_STATUS_XACT_ERROR, WinError 31).
         * ruby_ep0_service completes status with RXPKTRDY|DATAEND. */
        acm_ep0_rx.state = EP0_STATE_WAIT_LINE_CODING;
        {
            uint32_t csr = ruby_rd32(mac, EP0CSR_OFF) & EP0_W1C_BITS;

            csr |= EP0_SETUPPKTRDY;
            ruby_wr32(mac, EP0CSR_OFF, csr);
        }
    } else if (st[0] == 0x21 && st[1] == 0x22) {
        /* CDC SET_CONTROL_LINE_STATE: store DTR/RTS from wValue */
        ruby_acm_control_state = (uint16_t)value;
        ruby_acm_control_state_set++;
        ruby_ep0_ack(mac, t, key, len);
    } else if (st[0] == 0xA1 && st[1] == 0x21) {
        /* CDC GET_LINE_CODING: return stored 7B (not constant) */
        ruby_ep0_send(mac, t, key, ruby_acm_line_coding, 7, len);
    } else if (st[0] == 0xA1 && st[1] == 0x20) {
        ruby_ep0_stall(mac, t, key, len);
    } else if (ruby_enum_profile == 3 && st[0] == 0x21 &&
        st[1] >= 0x40 && st[1] <= 0x44 && len == 0) {
        /* ruby ECM: SET_ETHERNET_MULTICAST_FILTERS .. PACKET_FILTER */
        ruby_ep0_ack(mac, t, key, len);
    } else
        ruby_ep0_stall(mac, t, key, len);
}

extern kern_return_t kernel_thread_start(thread_continue_t, void *, thread_t *);
extern void thread_deallocate(thread_t);

void
ruby_ep0_service(vm_offset_t mac, uint32_t t)
{
    uint32_t v, epi;

    /*
     * 0196: the bus-reset two-beat moved to the callers (the polling
     * call sites and, in IRQ mode, the service workloop pass), so the
     * same beat is never sampled twice inside one pass.
     */

    /*
     * EPISR is W1C and is drained every round (vendor ISR inspects
     * EP0ISR|SETUPEND before clearing it).  SETUPEND means hardware
     * aborted the current data stage: drop the software context, do not
     * wait for TXPKTRDY and do not STALL.
     */
    epi = ruby_rd32(mac, EPISR_OFF);
    if (epi & EPISR_SETUPEND) {
        ruby_ep0_tx_pending = 0;
        ruby_ep0_tx_sent = 0;
        ruby_ep0_tx_total = 0;
        ruby_ep0_rewinds++;
    }
    if (epi)
        ruby_wr32(mac, EPISR_OFF, epi);

    v = ruby_rd32(mac, EP0CSR_OFF);

    if (!(v & EP0_SETUPPKTRDY) && (v & EP0_MAXPKTSZ_MSK) != 64) {
        ruby_ep0_set_maxpacket(mac);
        ruby_trace(t, RUBY_TR_NOTE, 2, v, ruby_rd32(mac, EP0CSR_OFF), 0);
        v = ruby_rd32(mac, EP0CSR_OFF);
    }
    if (v & EP0_SENTSTALL) {
        /* EP0_SENTSTALL is W1C; write it back to clear the stall. */
        ruby_ep0_sentstalls++;
        ruby_wr32(mac, EP0CSR_OFF,
            (ruby_rd32(mac, EP0CSR_OFF) & EP0_W1C_BITS) | EP0_SENTSTALL);
        if (ruby_ep0_sentstalls == 1 ||
            (ruby_ep0_sentstalls & 0xf) == 0)
            ruby_trace(t, RUBY_TR_NOTE, 3, v, 0, 0);
    }
    if (v & EP0_SETUPPKTRDY) {
        /* A new SETUP aborts any unfinished data stage. */
        ruby_ep0_tx_pending = 0;
        ruby_ep0_tx_sent = 0;
        ruby_ep0_tx_total = 0;
        ruby_probe_wr_pending = 0;
        ruby_cmd_out_pending = 0;
        ruby_ep0_capture(mac, t);
        return;
    }
    if (ruby_ep0_tx_pending)
        ruby_ep0_tx_service(mac, t);

    v = ruby_rd32(mac, EP0CSR_OFF);
    if (v & EP0_RXPKTRDY) {
        uint32_t count = ruby_rd32(mac, RXCOUNT0_OFF);
        uint32_t csr;

        if (acm_ep0_rx.state == EP0_STATE_WAIT_LINE_CODING) {
            /* 0229 isolation: consume 7B into the private slot, ACK RX+DATAEND,
             * then return BEFORE cmd_consume / TX-drain ever see these bytes. */
            if (count == 7) {
                ruby_ep0_read_fifo_bytes(mac, acm_ep0_rx.buf, 7);
                {
                    uint8_t *lc = acm_ep0_rx.buf;
                    uint32_t baud = lc[0] | (lc[1] << 8) | (lc[2] << 16) | (lc[3] << 24);
                    uint8_t fmt = lc[4], par = lc[5], bits = lc[6];
                    int ok = (baud == 300 || baud == 1200 || baud == 2400 || baud == 4800 ||
                              baud == 9600 || baud == 38400 || baud == 57600 || baud == 115200) &&
                             fmt <= 2 && par <= 2 &&
                             (bits == 5 || bits == 6 || bits == 7 || bits == 8 || bits == 16);
                    if (ok) {
                        ruby_acm_line_coding[0]=lc[0]; ruby_acm_line_coding[1]=lc[1];
                        ruby_acm_line_coding[2]=lc[2]; ruby_acm_line_coding[3]=lc[3];
                        ruby_acm_line_coding[4]=lc[4]; ruby_acm_line_coding[5]=lc[5];
                        ruby_acm_line_coding[6]=lc[6];
                        ruby_acm_line_coding_set++;
                    }
                }
            } else {
                ruby_ep0_drain_fifo(mac, count);
            }
            acm_ep0_rx.state = EP0_STATE_IDLE;
            csr = ruby_rd32(mac, EP0CSR_OFF) & EP0_W1C_BITS;
            ruby_wr32(mac, EP0CSR_OFF, csr | EP0_RXPKTRDY | EP0_DATAEND);
            ruby_trace(t, RUBY_TR_STATUS, 1, v, count, ruby_rd32(mac, EP0CSR_OFF));
            return;
        }
        if (ruby_cmd_out_pending) {
            if (count == ruby_cmd_out_len && count <= RUBY_CMD_MAX) {
                ruby_ep0_read_fifo_bytes(mac,
                    (uint8_t *)ruby_cmd_line, count);
                ruby_cmd_line[count] = '\0';
                ruby_cmd_out_pending = 0;
                ruby_cmd_submit(ruby_cmd_out_seq, ruby_cmd_line);
            } else {
                ruby_ep0_drain_fifo(mac, count);
                ruby_cmd_out_pending = 0;
                ruby_cmd_errors++;
                printf("RUBY CMD[%u]: bad len=%u\n",
                    ruby_cmd_out_seq, count);
            }
        } else if (ruby_probe_wr_pending) {
            uint32_t pa = ruby_probe_wr_pa;
            uint32_t val = 0;

            ruby_probe_wr_pending = 0;
            if (count == 4) {
                val = ruby_rd32(mac, FIFO0_OFF);
                if (ruby_probe_write32(pa, val)) {
                    uint32_t rb = 0;

                    (void)ruby_probe_read32(pa, &rb);
                    ruby_seq("PROBE_W32", pa, val);
                    printf("RUBY USB: probe w32[%08x]=%08x -> %08x\n",
                        pa, val, rb);
                } else {
                    printf("RUBY USB: probe w32 unmapped %08x\n", pa);
                }
            } else {
                ruby_ep0_drain_fifo(mac, count);
                printf("RUBY USB: probe w32 bad len=%u\n", count);
            }
        } else {
            ruby_ep0_drain_fifo(mac, count);
        }
        csr = ruby_rd32(mac, EP0CSR_OFF) & EP0_W1C_BITS;
        csr |= EP0_RXPKTRDY | EP0_DATAEND;
        ruby_wr32(mac, EP0CSR_OFF, csr);
        ruby_trace(t, RUBY_TR_STATUS, 0, v, count,
            ruby_rd32(mac, EP0CSR_OFF));
    }
}

/*
 * 0202: SOF-advancement watchdog.  A host port disable/enable cycle issues
 * no bus reset the device can catch (measured: bus_resets frozen through the
 * disable) and the MAC2 suspend interrupt never fires (suspend=0), so the
 * device is left detached with its D+ enable bit still set and no event to
 * recover on -- a physical replug was the only way back.  USB2 SOF is only
 * delivered to enabled ports, so a frozen frame number while configured
 * means the host port is gone; re-present the device with a full PHY
 * re-attach so the host re-detects it when the port is re-enabled.
 */
#define RUBY_FRAME_WD_MS 500u           /* SOF frozen this long = port lost */

void
ruby_usb_frame_watchdog(vm_offset_t mac)
{
    static uint32_t last_frame, last_change_ms, cooldown_until;
    static int primed;
    uint32_t frame;

    /*
     * 0333c: a host-initiated U2 suspend stops SOF without a bus reset.
     * Do not treat that as a lost port; the suspend/resume handler owns
     * the QMU freeze and re-kicks on resume.
     */
    if (ruby_usb_suspended) {
        primed = 0;
        return;
    }
    if (!ruby_cfg_seen || mac == 0) {
        primed = 0;
        return;
    }
    frame = ruby_rd32(mac, FRAME_NUM_OFF) & 0x7ffu;
    if (!primed) {
        primed = 1;
        last_frame = frame;
        last_change_ms = ruby_ms;
        return;
    }
    if (frame != last_frame) {
        last_frame = frame;
        last_change_ms = ruby_ms;
        return;
    }
    if (ruby_ms < cooldown_until)
        return;
    if (ruby_ms - last_change_ms < RUBY_FRAME_WD_MS)
        return;
    cooldown_until = ruby_ms + 5000;
    last_change_ms = ruby_ms;
    printf("RUBY USB: t=%u SOF frozen %u ms (cfg=1 frame=%u), re-attach\n",
        ruby_ms, RUBY_FRAME_WD_MS, frame);
    ruby_usb_reattach_owned(mac, ruby_phy_base);
    ruby_enum_assist_until = ruby_ms + 15000;
}

void
ruby_ep0_thread(void *arg, wait_result_t wr)
{
    (void)arg;
    (void)wr;
    for (;;) {
        uint32_t now = ruby_ms;
        int assist = ruby_enum_assist_until != 0 &&
            now < ruby_enum_assist_until;

        /*
         * A runtime reattach happens after the boot window, where EP0 is
         * serviced at 1 ms.  Run the boot-window 100 us cadence for a
         * bounded time so the host's descriptor/address sequence does
         * not lose the DATAEND race.
         */
        if (assist && ruby_cfg_seen &&
            ruby_enum_assist_until > now + 200)
            ruby_enum_assist_until = now + 200;
        assist = ruby_enum_assist_until != 0 &&
            now < ruby_enum_assist_until;
        if (ruby_irq_mode) {
            /*
             * 0196: EP0 and the reset two-beat live on the IRQ service
             * workloop (INTID160); this tick keeps command execution,
             * the EP2 polls and the attach/heartbeat work only.
             */
        } else if (assist) {
            for (uint32_t i = 0; i < 10; i++) {
                ruby_usb_reset_check(ruby_mac_base);
                ruby_ep0_service(ruby_mac_base, 0);
                delay(100);
            }
        } else {
            ruby_usb_reset_check(ruby_mac_base);
            ruby_ep0_service(ruby_mac_base, 0);
        }
        ruby_cmd_tick(ruby_mac_base);
        ruby_usb_attach_poll(ruby_mac_base, ruby_ippc_base);
        ruby_usb_frame_watchdog(ruby_mac_base);
        ruby_usb_heartbeat(ruby_mac_base, ruby_ippc_base);
        if (ruby_qmu_irq_mode) {
            /*
             * 0197: the EP2 data plane lives on the IRQ workloop.  The
             * tick keeps the two kick-based liveness duties only; every
             * mutation happens on the workloop.
             */
            ruby_ep2_tick_assist(ruby_mac_base);
        } else {
            ruby_tx_recover_poll(ruby_mac_base);
            ruby_ep2_status_poll(ruby_mac_base);
            ruby_ep2_push_log(ruby_mac_base);
            ruby_txbell_poll(ruby_mac_base);
            ruby_ep2_rx_poll(ruby_mac_base);
        }
        ruby_ms++;
        if (!assist)
            delay(1000);
    }
}

void
ruby_ep0_vendor_state(vm_offset_t mac, uint32_t t, uint32_t wlen)
{
    uint32_t v[16] __attribute__((aligned(16)));

    v[0] = 0x45503253u;         /* "EP2S" */
    v[1] = (ruby_push_seq & 0xffffu) | ((ruby_gpd_enq & 0xfu) << 16) |
        ((ruby_tx_busy & 1u) << 20) | ((ruby_ep_ready & 1u) << 21) |
        ((ruby_stall_seen & 0xffu) << 24);
    v[2] = ruby_push_tries;
    v[3] = ruby_rd32(mac, QISAR0_OFF);
    v[4] = ruby_rd32(mac, QISAR1_OFF);
    v[5] = ruby_rd32(mac, TQERRIR0_OFF);
    v[6] = ruby_rd32(mac, TQCSR1_OFF);
    v[7] = ruby_rd32(mac, TX1CSR0_OFF);
    v[8] = ruby_q1_last;
    v[9] = ruby_err_last;
    v[10] = ruby_recoveries;
    v[11] = ruby_busy_ticks;
    v[12] = ruby_rd32(mac, CAP_EP0FFSZ_OFF);
    v[13] = ruby_rd32(mac, CAP_EPNTXFFSZ_OFF);
    v[14] = ruby_rd32(mac, CAP_EPNRXFFSZ_OFF);
    v[15] = ruby_rd32(mac, CAP_EPINFO_OFF);
    ruby_ep0_send(mac, t, 0xc021, (const uint8_t *)v, sizeof(v), wlen);
}

/* 0265: read-only TX handoff black box (16 words, 0xC0/0x29). */
void
ruby_ep0_vendor_txprobe(vm_offset_t mac, uint32_t t, uint32_t wlen)
{
    uint32_t v[16] __attribute__((aligned(16)));

    v[0] = 0x35325854u;         /* "TX25" */
    v[1] = ruby_tx_kick_cnt;
    v[2] = ruby_tx_kick_src;
    v[3] = ruby_tx_kick_cnt ?
        (uint32_t)(ruby_ms - ruby_tx_kick_ms) : 0xffffffffu;
    v[4] = ruby_rd32(mac, TQCSR1_OFF);
    v[5] = ruby_rd32(mac, TQCPR1_OFF);
    v[6] = ruby_rd32(mac, TQHIAR1_OFF);
    v[7] = ruby_rd32(mac, TX1CSR0_OFF);
    v[8] = ruby_inflight;
    v[9] = (ruby_gpd_enq & 0xffu) | ((ruby_gpd_deq & 0xffu) << 8);
    v[10] = (uint32_t)ruby_ep2_hwo_bits();
    v[11] = ruby_rd32(mac, QISAR0_OFF);
    v[12] = ruby_rd32(mac, QISAR1_OFF);
    v[13] = ruby_bulk_dup_cnt;
    v[14] = ruby_bulk_dup_a;
    v[15] = ruby_bulk_dup_b;
    ruby_ep0_send(mac, t, 0xc029, (const uint8_t *)v, sizeof(v), wlen);
}

/* 0293: read-only audit counters (16 words, 0xC0/0x30). */
__attribute__((optnone)) void
ruby_ep0_vendor_audit(vm_offset_t mac, uint32_t t, uint32_t wlen)
{
    uint32_t v[16] __attribute__((aligned(16)));

    v[0] = 0x33323930u;         /* "0293" */
    v[1] = ruby_clr81_hits[0];
    v[2] = ruby_clr81_hits[1];
    v[3] = ruby_clr81_hits[2];
    v[4] = ruby_clr81_hits[3];
    v[5] = ruby_clr81_reqs;
    v[6] = 0;                   /* 0300: EP_RST no longer fires from resume */
    v[7] = ruby_resume_vendor_cnt;
    v[8] = ruby_ep2_tx_restarts;
    v[9] = (ruby_recover_suppressed[0] & 0xffu) |
        ((ruby_recover_suppressed[1] & 0xffu) << 8) |
        ((ruby_recover_suppressed[2] & 0xffu) << 16);
    v[10] = (uint32_t)ruby_recover_mask;
    v[11] = ruby_txkick_starts;
    v[12] = ruby_tx_kick_total[RUBY_TX_SRC_PUSH];
    v[13] = ruby_tx_reset_tries;
    v[14] = ruby_tx_queue_started;
    v[15] = (ruby_gpd_enq & 0xffu) | ((ruby_gpd_deq & 0xffu) << 8) |
        ((ruby_inflight & 0xffu) << 16);
    ruby_ep0_send(mac, t, 0xc030, (const uint8_t *)v, sizeof(v), wlen);
}

/* Vendor IN request 0xC0/0x22: read-only queue diagnostics. */
void
ruby_ep0_vendor_diag(vm_offset_t mac, uint32_t t, uint32_t wlen)
{
    uint32_t v[8];
    uint32_t txcpr, txhiar, i;
    uint64_t hwo = 0;

    if (!ruby_dma_uc)
        ruby_dc_civac(ruby_gpd_ring, RUBY_GPD_RING_SZ);
    for (i = 0; i < ruby_tx_ring_n; i++)
        if (RUBY_GPD_SLOT(i)[0] & 1u)
            hwo |= 1ull << i;
    txcpr = ruby_rd32(mac, TQCPR1_OFF);
    txhiar = ruby_rd32(mac, TQHIAR1_OFF);

    v[0] = 0x45503244u;         /* "EP2D" */
    v[1] = txcpr;
    v[2] = ((txhiar >> 8) & 0xfu) |
        ((ruby_popcount64(hwo) & 0xffu) << 8) |
        ((ruby_inflight & 0xfu) << 16) | ((ruby_gpd_enq & 0xfu) << 20) |
        ((ruby_gpd_deq & 0xfu) << 24);
    v[3] = ruby_txdone_count;
    v[4] = ruby_recoveries;
    v[5] = ruby_rd32(mac, QISAR0_OFF);
    v[6] = ruby_rd32(mac, QISAR1_OFF);
    v[7] = ruby_rd32(mac, TQERRIR0_OFF);
    ruby_ep0_send(mac, t, 0xc022, (const uint8_t *)v, sizeof(v), wlen);
}

/* Vendor IN request 0xC0/0x23: read-only EP2 RX diagnostics. */
void
ruby_ep0_vendor_rx(vm_offset_t mac, uint32_t t, uint32_t wlen)
{
    uint32_t v[16] __attribute__((aligned(16)));
    uint32_t hwo = 0, i;

    if (!ruby_rx_uc)
        ruby_dc_civac(ruby_rx_gpd_ring_cpu, RUBY_RX_GPD_RING_SZ);
    for (i = 0; i < ruby_rx_ring_n; i++)
        if (ruby_rx_gpd_ring_cpu[i * 16] & 1u)
            hwo |= 1u << i;

    v[0] = 0x45503252u;         /* "EP2R" */
    v[1] = ruby_rx_packets;
    v[2] = ruby_rx_bytes;
    v[3] = ruby_rx_zlp;
    v[4] = ruby_rx_last_len;
    v[5] = ruby_rx_crc;
    v[6] = ruby_rd32(mac, RQCPR1_OFF);
    v[7] = ruby_rd32(mac, RQHIAR1_OFF);
    v[8] = ruby_rd32(mac, RQCSR1_OFF);
    v[9] = ruby_rd32(mac, QISAR0_OFF);
    v[10] = ruby_rd32(mac, QISAR1_OFF);
    v[11] = ruby_rd32(mac, RQERRIR0_OFF);
    v[12] = ruby_rd32(mac, RQERRIR1_OFF);
    v[13] = ruby_rx_errors;
    v[14] = (ruby_rx_empty & 0xffffu) | ((ruby_rx_ext_bad & 0xffffu) << 16);
    v[15] = (ruby_rx_deq & 0xfu) | ((hwo & 0xfu) << 4) |
        ((ruby_rx_bypasses & 0xffu) << 8) |
        ((ruby_rx_done_events & 0xffffu) << 16);
    ruby_ep0_send(mac, t, 0xc023, (const uint8_t *)v, sizeof(v), wlen);
}

/* Vendor IN request 0xC0/0x24: raw current/prev/next RX GPD + RX CSRs. */
__attribute__((optnone)) void
ruby_ep0_vendor_rx_gpd(vm_offset_t mac, uint32_t t, uint32_t wlen)
{
    uint32_t v[16] __attribute__((aligned(16)));
    uint32_t rqcpr, rqhiar, rqcsr, rx0, rx1, rx2, hwo = 0, cur, i;
    uint32_t *g;

    if (!ruby_rx_uc)
        ruby_dc_civac(ruby_rx_gpd_ring_cpu, RUBY_RX_GPD_RING_SZ);
    for (i = 0; i < ruby_rx_ring_n; i++)
        if (ruby_rx_gpd_ring_cpu[i * 16] & 1u)
            hwo |= 1u << i;

    rqcpr = ruby_rd32(mac, RQCPR1_OFF);
    rqhiar = ruby_rd32(mac, RQHIAR1_OFF);
    rqcsr = ruby_rd32(mac, RQCSR1_OFF);
    rx0 = ruby_rd32(mac, RX1CSR0_OFF);
    rx1 = ruby_rd32(mac, RX1CSR1_OFF);
    rx2 = ruby_rd32(mac, RX1CSR2_OFF);
    cur = ruby_ep2_rx_cur_slot(mac);

    v[0] = 0x47325045u;         /* "EP2G" */
    v[1] = rqcpr;
    v[2] = rqhiar;
    v[3] = rqcsr;
    v[4] = rx0;
    v[5] = rx1;
    v[6] = rx2;
    v[7] = hwo;
    v[8] = cur;
    v[9] = v[10] = v[11] = v[12] = v[13] = v[14] = 0;
    if (cur != 0xffu) {
        uint32_t prev = (cur + ruby_rx_ring_n - 1u) % ruby_rx_ring_n;
        uint32_t next = (cur + 1u) % ruby_rx_ring_n;

        g = (uint32_t *)(ruby_rx_gpd_ring_cpu + cur * 16);
        v[9] = g[0];
        v[10] = g[1];
        v[11] = g[2];
        v[12] = g[3];
        v[13] = *(uint32_t *)(ruby_rx_gpd_ring_cpu + prev * 16 + 12);
        v[14] = *(uint32_t *)(ruby_rx_gpd_ring_cpu + next * 16 + 12);
    }
    v[15] = (ruby_rx_zlp_err & 0xffffu) |
        ((ruby_rx_stall_seen & 1u) << 16) |
        ((ruby_rx_ready & 1u) << 31);
    ruby_ep0_send(mac, t, 0xc024, (const uint8_t *)v, sizeof(v), wlen);
}

/* Vendor IN request 0xC0/0x26: reset the RX ring/counters for a clean test. */
void
ruby_ep0_vendor_rx_reset(vm_offset_t mac, uint32_t t, uint32_t wlen)
{
    uint32_t v[1];

    ruby_ep2_rx_reset(mac, 1);
    v[0] = 0x4b4f5852u;         /* "RXOK" */
    ruby_ep0_send(mac, t, 0xc026, (const uint8_t *)v, sizeof(v), wlen);
}

/* Vendor IN request 0xC0/0x27: EP0 state machine counters. */
void
ruby_ep0_vendor_ep0_diag(vm_offset_t mac, uint32_t t, uint32_t wlen)
{
    uint32_t v[16] __attribute__((aligned(16)));

    v[0] = 0x44305045u;         /* "EP0D" */
    v[1] = ruby_ep0_setups;
    v[2] = ruby_ep0_short;
    v[3] = ruby_ep0_long;
    v[4] = ruby_ep0_txpkts;
    v[5] = ruby_ep0_dataends;
    v[6] = ruby_ep0_sentstalls;
    v[7] = ruby_ep0_rewinds;
    v[8] = ruby_bus_resets;
    v[9] = (ruby_config & 0xffu) | ((ruby_ep_ready & 1u) << 8) |
        ((ruby_rx_ready & 1u) << 9);
    v[10] = ruby_rd32(mac, EP0CSR_OFF);
    v[11] = ruby_rd32(mac, EPISR_OFF);
    v[12] = (ruby_ep0_tx_pending & 1u) |
        ((ruby_ep0_tx_sent & 0xffffu) << 8) |
        (((ruby_ep0_fifo_blocked > 0xffu) ? 0xffu :
            ruby_ep0_fifo_blocked) << 24);
    v[13] = (ruby_ep0_tx_total & 0xffffu) |
        ((ruby_ep0_tx_waits & 0xffffu) << 16);
    v[14] = ruby_ep0_fifo_waits;
    v[15] = ruby_ms;
    ruby_ep0_send(mac, t, 0xc027, (const uint8_t *)v, sizeof(v), wlen);
}

/* Vendor IN request 0xC0/0x28: 200-byte pattern for the >64B path. */
void
ruby_ep0_vendor_ep0_bulk(vm_offset_t mac, uint32_t t, uint32_t wlen)
{
    uint8_t pat[200];
    uint32_t i;

    for (i = 0; i < sizeof(pat); i++)
        pat[i] = (uint8_t)(0xa5u ^ (i & 0xffu));
    ruby_ep0_send(mac, t, 0xc028, pat, sizeof(pat), wlen);
}

/*
 * Vendor IN 0xC0/0x2B: SWEETLOG snapshot descriptor.  The console ring lives
 * in sweet_ufs.c as a static array, so this never reaches into it: that file
 * already exports sweet_log_position()/sweet_log_copy() for the EP2 stream,
 * and the EP0 path reuses them.  Layout, little endian, 32 B:
 *   u32 magic "SLOG" | u32 version | u32 ring size | u64 total | 3 x u32 pad
 * The host reads this first and snapshots total, so it can stop at a boundary
 * that will not move while it pulls the slices.
 */
#define RUBY_LOG_MAGIC  0x474f4c53u     /* "SLOG" */
#define RUBY_LOG_SIZE   (4u << 20)      /* SWEET_LOG_SIZE, sweet_ufs.c */
#define RUBY_LOG_SLICE  64u

/* 0147 caps: v[1] protocol 2, v[6] caps, v[7] counters. */
#define RUBY_CAP_EP0_CMD  (1u << 0)     /* 0x40/0x2E command channel */
#define RUBY_CAP_COOP     (1u << 1)     /* command runs from the 1 ms tick */
#define RUBY_CAP_SEQ      (1u << 2)     /* seq/done correlation */
#define RUBY_CAP_EP2OUT   (1u << 3)     /* legacy EP2 OUT parser */
#define RUBY_CAP_CMDLEN(x) (((x) & 0xffu) << 8)

void
ruby_ep0_vendor_log_info(vm_offset_t mac, uint32_t t, uint32_t wlen)
{
    uint64_t total = sweet_log_position();
    uint32_t v[8];

    v[0] = RUBY_LOG_MAGIC;
    v[1] = 2;
    v[2] = RUBY_LOG_SIZE;
    v[3] = (uint32_t)total;
    v[4] = (uint32_t)(total >> 32);
    /*
     * 0146a mode word: the host can tell which line it is talking to
     * without scraping the boot log.  bit0 EP2 IN log, bit1 probe writes,
     * bit2 EP2 TX QMU started, bit3 EP2 RX QMU started.
     */
    v[5] = (ruby_ep2log_on ? (1u << 0) : 0) |
        (ruby_probe_enabled ? (1u << 1) : 0) |
        (ruby_ep_ready ? (1u << 2) : 0) |
        (ruby_rx_ready ? (1u << 3) : 0);
    v[6] = RUBY_CAP_EP0_CMD | RUBY_CAP_COOP | RUBY_CAP_SEQ |
        RUBY_CAP_EP2OUT | RUBY_CAP_CMDLEN(RUBY_CMD_MAX);
    v[7] = (ruby_cmd_done & 0xffffu) |
        ((ruby_cmd_busy & 1u) << 16) |
        ((ruby_cmd_busy_rejects & 0xffu) << 24);
    ruby_ep0_send(mac, t, 0xc02b, (const uint8_t *)v, sizeof(v), wlen);
}

/*
 * Vendor IN 0xC0/0x2C: safe 32-bit MMIO read.
 *   wValue = address bits 0-15, wIndex = bits 16-31, wLength = 4.
 * Only the mapped/whitelisted regions are accepted.
 */
void
ruby_ep0_vendor_probe_read(vm_offset_t mac, uint32_t t, uint32_t value,
    uint32_t index, uint32_t wlen)
{
    uint32_t pa = ((index & 0xffffu) << 16) | (value & 0xffffu);
    uint32_t v;

    if (wlen != 4 || !ruby_probe_read32(pa, &v)) {
        ruby_ep0_stall(mac, t, 0xc02c, wlen);
        return;
    }
    ruby_ep0_send(mac, t, 0xc02c, (const uint8_t *)&v, 4, wlen);
}

/*
 * Vendor OUT 0x40/0x2D: safe 32-bit MMIO write.
 *   wValue/wIndex = address, 4-byte data stage follows.
 * The setup only latches the address; ruby_ep0_service() consumes the data
 * stage, performs the write and ACKs.  Writes are locked unless rubyprobe=1.
 */
void
ruby_ep0_vendor_probe_write(vm_offset_t mac, uint32_t t, uint32_t value,
    uint32_t index, uint32_t wlen)
{
    uint32_t pa = ((index & 0xffffu) << 16) | (value & 0xffffu);

    if (!ruby_probe_enabled || wlen != 4 ||
        !ruby_probe_lookup(pa, 4, NULL)) {
        ruby_ep0_stall(mac, t, 0xc02d, wlen);
        return;
    }
    ruby_probe_wr_pa = pa;
    ruby_probe_wr_pending = 1;
    /*
     * 0131b: acknowledge the SETUP without DATAEND so the 4-byte OUT data
     * stage can arrive.  Without this the host stalled the control transfer
     * (EPIPE) before ruby_ep0_service() ever saw EP0_RXPKTRDY.
     */
    {
        uint32_t csr = ruby_rd32(mac, EP0CSR_OFF) & EP0_W1C_BITS;

        csr |= EP0_SETUPPKTRDY;
        ruby_wr32(mac, EP0CSR_OFF, csr);
    }
}

/*
 * 0147: vendor OUT 0x40/0x2E, one command line in the data stage.
 *   wValue = sequence, wLength = 1..64.  The setup is ACKed without
 *   DATAEND; ruby_ep0_service() copies the line and queues it.  The
 *   command runs from the 1 ms tick, not from the EP0/RX context.
 */
void
ruby_ep0_vendor_cmd(vm_offset_t mac, uint32_t t, uint32_t value,
    uint32_t index, uint32_t wlen)
{
    uint32_t csr;

    (void)index;
    if (wlen == 0 || wlen > RUBY_CMD_MAX) {
        ruby_ep0_stall(mac, t, 0x402e, wlen);
        return;
    }
    ruby_cmd_out_seq = value & 0xffffu;
    ruby_cmd_out_len = wlen;
    ruby_cmd_out_pending = 1;
    csr = ruby_rd32(mac, EP0CSR_OFF) & EP0_W1C_BITS;
    csr |= EP0_SETUPPKTRDY;
    ruby_wr32(mac, EP0CSR_OFF, csr);
    ruby_trace(t, RUBY_TR_NOTE, 10, value, wlen, 0);
}

/*
 * Vendor IN 0xC0/0x2A: one slice of the console ring.
 *   wValue = offset bits 0-15, wIndex = bits 16-31, wLength = 8..64.
 *
 * The offset comes straight from the host, so it is validated here:
 * sweet_log_copy() subtracts its cursor from the total, and an offset past
 * the end would wrap that subtraction and stream from the wrong place.  Out
 * of range is a STALL, never a read outside the ring.
 */
void
ruby_ep0_vendor_log(vm_offset_t mac, uint32_t t, uint32_t value,
    uint32_t index, uint32_t wlen)
{
    uint64_t off = ((uint64_t)index << 16) | (value & 0xffffu);
    uint64_t pos = off;
    uint64_t total;
    uint8_t buf[RUBY_LOG_SLICE];
    uint32_t want, n;

    /*
     * sweet_log_copy() silently skips ahead when the cursor is more than one
     * ring behind, which would return bytes from the wrong offset.  Refuse
     * anything outside the live window instead, so the host sees a STALL
     * rather than data it cannot trust.
     */
    total = sweet_log_position();
    if (off >= total || total - off > RUBY_LOG_SIZE) {
        ruby_ep0_stall(mac, t, 0xc02a, wlen);
        return;
    }
    want = wlen > sizeof(buf) ? (uint32_t)sizeof(buf) : wlen;
    n = sweet_log_copy(&pos, (char *)buf, want);
    if (!n) {
        ruby_ep0_stall(mac, t, 0xc02a, wlen);
        return;
    }
    ruby_ep0_send(mac, t, 0xc02a, buf, n, wlen);
}

/*
 * Put EP0 back to a known state while the device is off the bus: reset the
 * endpoint, drop whatever the previous host left in the RX FIFO, and clear
 * the W1C status bits.  MTU3 has no FLUSHFIFO for EP0, so TX is left alone;
 * the next packet write overwrites it.
 */
void
ruby_ep0_quiet_reset(vm_offset_t mac)
{
    uint32_t count, csr, i;

    ruby_wr32(mac, EP_RST_OFF, 1u << 0);
    ruby_wr32(mac, EP_RST_OFF, 0);

    count = ruby_rd32(mac, RXCOUNT0_OFF);
    if (count > 512u)
        count = 512u;
    for (i = 0; i < count; i++)
        (void)ruby_rd8(mac, FIFO0_OFF);

    csr = ruby_rd32(mac, EP0CSR_OFF) & EP0_W1C_BITS;
    csr |= EP0_RXPKTRDY | EP0_SETUPPKTRDY | EP0_SENTSTALL;
    ruby_wr32(mac, EP0CSR_OFF, csr);
}

/*
 * Redo the detach/attach without leaving the window: used when the host
 * never reacts to the first attach.  Same order as the probe path.
 */

#endif /* ARM64_BOARD_CONFIG_SWEET */
