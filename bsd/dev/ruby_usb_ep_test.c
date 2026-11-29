/*
 * 0331: EP0 0x2E test channel.
 *
 * Gate: rubyep_test=1 (default 0).  The host writes "t331 <cmd>" through
 * the EP0 command runner and reads the 16-word mailbox through the
 * vendor IN request 0xC0/0x31.  Commands only exercise the existing
 * EP1 QMU data path and the configuration layer; no new data-plane
 * behavior is added when the gate is off.
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)

#include <sys/param.h>
#include <sys/systm.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>

#include "ruby_hal.h"
#include "ruby_usb_mac.h"
#include "ruby_usb_ep.h"
#include "ruby_usb_io.h"
#include "ruby_usb_qmu.h"
#include "ruby_usb_config.h"
#include "ruby_usb_gadget.h"
#include "ruby_usb_ep_test.h"

int ruby_ep_test_on;

extern volatile uint32_t ruby_ep_ready;
extern volatile uint32_t ruby_rx_ready;
extern uint32_t ruby_rx_packets;
extern uint32_t ruby_rx_bytes;
extern uint32_t ruby_rx_errors;
extern uint32_t ruby_rx_crc;
extern uint32_t ruby_rx_zlp;
extern int ruby_echo_en;
extern int ruby_qmu_irq_mode;
extern int ruby_usb_irq_kick(void);

#define RUBY_EP_TEST_BUF 16384u
static uint32_t ruby_ep_test_box[16];
static uint32_t ruby_ep_test_seq;
static uint8_t ruby_ep_test_buf[RUBY_EP_TEST_BUF];
/* 0334b4: DMA-visible source for the per-endpoint T2 transfers. */
static uint8_t ruby_ep_test_dma[512] __attribute__((aligned(64)));

static uint32_t
t331_fill(uint32_t code, uint32_t status)
{
    ruby_ep_test_seq++;
    ruby_ep_test_box[0] = RUBY_EP_TEST_MAGIC;
    ruby_ep_test_box[1] = ruby_ep_test_seq;
    ruby_ep_test_box[2] = code;
    ruby_ep_test_box[3] = status;
    return ruby_ep_test_seq;
}

static void
t331_put(uint32_t idx, uint32_t v)
{
    if (idx < 16)
        ruby_ep_test_box[idx] = v;
}

static const char *
t331_skip(const char *p)
{
    while (*p == ' ' || *p == '\t')
        p++;
    return p;
}

static int
t331_u32(const char **pp, uint32_t *out)
{
    const char *p = t331_skip(*pp);
    uint32_t v = 0;
    int n = 0;

    while (*p >= '0' && *p <= '9') {
        v = v * 10u + (uint32_t)(*p - '0');
        p++;
        n++;
        if (n > 9)
            return -1;
    }
    if (!n)
        return -1;
    *out = v;
    *pp = p;
    return 0;
}

static int
t331_pref(const char *p, const char *w)
{
    while (*w) {
        if (*p != *w)
            return 0;
        p++;
        w++;
    }
    return 1;
}

static int
t331_word(const char *p, const char *w)
{
    while (*w) {
        if (*p != *w)
            return 0;
        p++;
        w++;
    }
    return *p == '\0' || *p == ' ' || *p == '\t';
}

void
ruby_ep_test_init(void)
{
    int on = 0;

    PE_parse_boot_argn("rubyep_test", &on, sizeof(on));
    ruby_ep_test_on = (on == 1);
    printf("RUBY EP TEST: 0331 channel %s (rubyep_test=%d)\n",
        ruby_ep_test_on ? "on" : "off", on);
}

static void
t331_caps(vm_offset_t mac)
{
    uint32_t n = 0, i, w = 4;

    t331_fill(RUBY_EP_TEST_CAPS, 0);
    t331_put(4, ruby_usb_cfg_cap[0]);
    t331_put(5, ruby_usb_cfg_cap[1]);
    t331_put(6, ruby_usb_cfg_cap[2]);
    t331_put(7, ruby_usb_cfg_cap[3]);
    for (i = 0; i < RUBY_EP_MAX && w + 1 < 16; i++) {
        if (!ruby_eps[i].valid)
            continue;
        t331_put(w++, ((uint32_t)ruby_eps[i].addr << 16) | ruby_eps[i].mps);
        n++;
    }
    t331_put(3, 0);
    t331_put(8, n);
    printf("RUBY EP TEST: 0331 caps ep=%u caps=%u/%u/%u/%u\n", n,
        ruby_rd32(mac, CAP_EP0FFSZ_OFF), ruby_rd32(mac, CAP_EPNTXFFSZ_OFF),
        ruby_rd32(mac, CAP_EPNRXFFSZ_OFF), ruby_rd32(mac, CAP_EPINFO_OFF));
}

static void
t331_stat(vm_offset_t mac)
{
    t331_fill(RUBY_EP_TEST_STAT, 0);
    t331_put(4, (uint32_t)ruby_ep_ready | ((uint32_t)ruby_rx_ready << 1) |
        ((uint32_t)ruby_inflight << 8));
    t331_put(5, ruby_rx_packets);
    t331_put(6, ruby_rx_bytes);
    t331_put(7, ruby_rx_errors | (ruby_rx_zlp << 16));
    t331_put(8, ruby_gpd_enq | (ruby_gpd_deq << 16));
    t331_put(9, ruby_rd32(mac, TQCSR1_OFF));
    t331_put(10, ruby_rd32(mac, RQCSR1_OFF));
    t331_put(11, ruby_ep2_cur_slot(mac) |
        (ruby_ep2_rx_cur_slot(mac) << 8) | (ruby_rx_deq << 16));
    t331_put(12, ruby_rx_crc);
}

static void
t331_conf(vm_offset_t mac, const char *p)
{
    uint32_t ring, inf, gpd;
    int status = 0;

    if (t331_u32(&p, &ring) || t331_u32(&p, &inf) || t331_u32(&p, &gpd)) {
        t331_fill(RUBY_EP_TEST_CONF, 22);
        return;
    }
    if (ring < 8u || ring > RUBY_GPD_NUM || inf < 1u || inf >= ring ||
        gpd < 64u || gpd > 16384u || (gpd % 512u) != 0) {
        t331_fill(RUBY_EP_TEST_CONF, 22);
        printf("RUBY EP TEST: 0331 conf reject %u/%u/%u\n", ring, inf, gpd);
        return;
    }
    if (ruby_inflight != 0) {
        t331_fill(RUBY_EP_TEST_CONF, 16);
        printf("RUBY EP TEST: 0331 conf busy inf=%u\n", ruby_inflight);
        return;
    }
    if (ruby_ep2_qmu_stop(mac) != 0) {
        t331_fill(RUBY_EP_TEST_CONF, 5);
        return;
    }
    ruby_tx_ring_n = ring;
    ruby_inflight_max = inf;
    ruby_tx_gpd_len = gpd;
    ruby_ep2_ring_reset(mac);
    if (ruby_ep2_qmu_prepare(mac) != 0)
        status = 5;
    t331_fill(RUBY_EP_TEST_CONF, (uint32_t)status);
    printf("RUBY EP TEST: 0331 conf %u/%u/%u status=%d\n",
        ring, inf, gpd, status);
}

static void
t331_queue(vm_offset_t mac, const char *p)
{
    uint32_t len, i, n;

    if (t331_u32(&p, &len) || len == 0 || len > RUBY_EP_TEST_BUF) {
        t331_fill(RUBY_EP_TEST_QUEUE, 22);
        return;
    }
    for (i = 0; i < len; i++)
        ruby_ep_test_buf[i] = (uint8_t)(i & 0xffu);
    n = ruby_ep2_data_enqueue(ruby_ep_test_buf, len);
    if (ruby_qmu_irq_mode)
        ruby_usb_irq_kick();
    else
        ruby_ep2_push_log(mac);
    t331_fill(RUBY_EP_TEST_QUEUE, n);
}

static void
t331_drain(vm_offset_t mac, const char *p)
{
    uint32_t ms = 2000u, t0, spins = 0;

    (void)t331_u32(&p, &ms);
    if (ms > 10000u)
        ms = 10000u;
    t0 = ruby_ms;
    while (ruby_inflight != 0 && (uint32_t)(ruby_ms - t0) < ms) {
        delay(1000);
        spins++;
    }
    t331_fill(RUBY_EP_TEST_DRAIN,
        (ruby_inflight == 0) ? 0u : 110u);
    t331_put(4, ruby_inflight);
    t331_put(5, spins);
    (void)mac;
}

/*
 * 0334b4 T2 batch: bring up every endpoint slot once, queue one 512 B
 * short packet on each TX slot and arm each RX slot, then restore the
 * default EP1 pair so the verified data path stays live for this boot.
 */
static void
t331_epmap(void)
{
    int rc = ruby_epfifo_map();
    uint32_t i;

    t331_fill(RUBY_EP_TEST_EPMAP, (rc == 0) ? 0u : 5u);
    for (i = 1; i <= 8; i++)
        t331_put(3 + i, ruby_epfifo_addr[0][i]);
    for (i = 1; i <= 4; i++)
        t331_put(11 + i, ruby_epfifo_addr[1][i]);
    printf("RUBY EP TEST: 0334b4 epmap tx=%02x/%02x/%02x/%02x "
        "rx=%02x/%02x/%02x/%02x\n", ruby_epfifo_addr[0][1] >> 9,
        ruby_epfifo_addr[0][2] >> 9, ruby_epfifo_addr[0][3] >> 9,
        ruby_epfifo_addr[0][4] >> 9, ruby_epfifo_addr[1][1] >> 9,
        ruby_epfifo_addr[1][2] >> 9, ruby_epfifo_addr[1][3] >> 9,
        ruby_epfifo_addr[1][4] >> 9);
}

static void
t331_epfill(uint32_t len)
{
    uint32_t i;

    if (len > sizeof(ruby_ep_test_dma))
        len = sizeof(ruby_ep_test_dma);
    for (i = 0; i < len; i++)
        ruby_ep_test_dma[i] = (uint8_t)((i * 7u + 3u) & 0xffu);
}

static uint32_t
t331_eptx_one(vm_offset_t mac, uint32_t ep, uint32_t len)
{
    uint64_t pa = ruby_dma_pa(ruby_ep_test_dma);
    uint32_t addr = ruby_epfifo_addr[0][ep];
    int rc;

    /* 0309 rule: stay one byte under MPS so the GPD ends on a short
     * packet; an exact 512 B frame needs a ZLP the test path does not
     * pipeline. */
    if (len > 511u)
        len = 511u;
    if (ep == 0 || ep > 8u || addr == 0xffffffffu || !pa)
        return 22u;
    rc = ruby_ep_tx_begin(mac, ep, addr);
    if (rc == 0)
        rc = ruby_ep_tx_send(mac, ep, ruby_ep_test_dma, pa, len, 100u);
    return (uint32_t)rc;
}

static int
t331_ep_restore_default(vm_offset_t mac)
{
    int rc = 0;

    if (ruby_ep_tx_begin(mac, 1, ruby_epfifo_addr[0][1]) != 0)
        rc = 5;
    if (ruby_ep_rx_begin(mac, 1, ruby_epfifo_addr[1][1]) != 0)
        rc = (rc == 0) ? 5 : rc;
    return rc;
}

static void
t331_eptx(vm_offset_t mac, const char *p)
{
    uint32_t ep, len = 512u, st;

    if (t331_u32(&p, &ep)) {
        t331_fill(RUBY_EP_TEST_EPTX, 22);
        return;
    }
    (void)t331_u32(&p, &len);
    if (len == 0 || len > 512u)
        len = 512u;
    if (ruby_epfifo_map() != 0) {
        t331_fill(RUBY_EP_TEST_EPTX, 5);
        return;
    }
    t331_epfill(len);
    st = t331_eptx_one(mac, ep, len);
    t331_fill(RUBY_EP_TEST_EPTX, st);
    t331_put(4, ep);
    t331_put(5, ruby_epfifo_addr[0][ep]);
    t331_put(6, ruby_rd32(mac, TQCSR1_OFF));
    t331_put(7, ruby_rd32(mac, QISAR0_OFF));
    t331_put(8, ruby_rd32(mac, TQCPR1_OFF));
    printf("RUBY EP TEST: 0334b4 eptx ep=%u addr=0x%x st=%u "
        "tq=%08x q0=%08x\n", ep, ruby_epfifo_addr[0][ep], st,
        ruby_rd32(mac, TQCSR1_OFF), ruby_rd32(mac, QISAR0_OFF));
}

static void
t331_eprx(vm_offset_t mac, const char *p)
{
    uint32_t ep, st;

    if (t331_u32(&p, &ep)) {
        t331_fill(RUBY_EP_TEST_EPRX, 22);
        return;
    }
    if (ruby_epfifo_map() != 0) {
        t331_fill(RUBY_EP_TEST_EPRX, 5);
        return;
    }
    if (ep == 0 || ep > 8u || ruby_epfifo_addr[1][ep] == 0xffffffffu) {
        t331_fill(RUBY_EP_TEST_EPRX, 22);
        return;
    }
    st = (uint32_t)ruby_ep_rx_begin(mac, ep, ruby_epfifo_addr[1][ep]);
    t331_fill(RUBY_EP_TEST_EPRX, st);
    t331_put(4, ep);
    t331_put(5, ruby_epfifo_addr[1][ep]);
    t331_put(6, ruby_rd32(mac, RQCSR1_OFF));
    t331_put(7, ruby_rd32(mac, RX1CSR2_OFF));
    printf("RUBY EP TEST: 0334b4 eprx ep=%u addr=0x%x st=%u rq=%08x\n",
        ep, ruby_epfifo_addr[1][ep], st, ruby_rd32(mac, RQCSR1_OFF));
}

static void
t331_epall(vm_offset_t mac, const char *p)
{
    uint32_t len = 512u, ep, st, ok_tx = 0, tmo_tx = 0, err_tx = 0;
    uint32_t ok_rx = 0, err_rx = 0, rst;

    (void)t331_u32(&p, &len);
    if (len == 0 || len > 512u)
        len = 512u;
    if (ruby_epfifo_map() != 0) {
        t331_fill(RUBY_EP_TEST_EPALL, 5);
        return;
    }
    t331_epfill(len);
    for (ep = 1; ep <= 8u; ep++) {
        if (ruby_epfifo_addr[0][ep] == 0xffffffffu) {
            err_tx |= 1u << ep;
            continue;
        }
        st = t331_eptx_one(mac, ep, len);
        if (st == 0)
            ok_tx |= 1u << ep;
        else if (st == 110u)
            tmo_tx |= 1u << ep;
        else
            err_tx |= 1u << ep;
        printf("RUBY EP TEST: 0334b4 epall tx ep=%u addr=0x%x st=%u\n",
            ep, ruby_epfifo_addr[0][ep], st);
    }
    for (ep = 1; ep <= 8u; ep++) {
        if (ruby_epfifo_addr[1][ep] == 0xffffffffu) {
            err_rx |= 1u << ep;
            continue;
        }
        st = (uint32_t)ruby_ep_rx_begin(mac, ep,
            ruby_epfifo_addr[1][ep]);
        if (st == 0)
            ok_rx |= 1u << ep;
        else
            err_rx |= 1u << ep;
        printf("RUBY EP TEST: 0334b4 epall rx ep=%u addr=0x%x st=%u\n",
            ep, ruby_epfifo_addr[1][ep], st);
    }
    rst = (uint32_t)t331_ep_restore_default(mac);
    t331_fill(RUBY_EP_TEST_EPALL, rst);
    t331_put(4, ok_tx);
    t331_put(5, tmo_tx);
    t331_put(6, err_tx);
    t331_put(7, ok_rx);
    t331_put(8, err_rx);
    t331_put(9, ruby_rd32(mac, TQCSR1_OFF));
    t331_put(10, ruby_rd32(mac, RQCSR1_OFF));
    printf("RUBY EP TEST: 0334b4 epall done ok_tx=%02x tmo_tx=%02x "
        "err_tx=%02x ok_rx=%02x err_rx=%02x restore=%u\n",
        ok_tx, tmo_tx, err_tx, ok_rx, err_rx, rst);
}

int
ruby_ep_test_cmd(vm_offset_t mac, char *line)
{
    const char *p;

    if (!ruby_ep_test_on)
        return 0;
    if (!(line[0] == 't' && line[1] == '3' && line[2] == '3' &&
        line[3] == '1' && (line[4] == ' ' || line[4] == '\t' ||
        line[4] == '\0')))
        return 0;
    p = t331_skip(line + 4);

    if (t331_word(p, "caps")) {
        t331_caps(mac);
    } else if (t331_word(p, "stat")) {
        t331_stat(mac);
    } else if (t331_word(p, "resetcrc")) {
        ruby_rx_crc = 2166136261u;
        ruby_rx_packets = 0;
        ruby_rx_bytes = 0;
        ruby_rx_errors = 0;
        ruby_rx_zlp = 0;
        t331_fill(RUBY_EP_TEST_RESCRC, 0);
    } else if (t331_word(p, "crc")) {
        t331_fill(RUBY_EP_TEST_CRC, 0);
        t331_put(4, ruby_rx_crc);
        t331_put(5, ruby_rx_packets);
        t331_put(6, ruby_rx_bytes);
        t331_put(7, ruby_rx_errors);
    } else if (t331_pref(p, "conf ")) {
        t331_conf(mac, p + 5);
    } else if (t331_pref(p, "queue ")) {
        t331_queue(mac, p + 6);
    } else if (t331_word(p, "drain")) {
        t331_drain(mac, p + 5);
    } else if (t331_word(p, "halt")) {
        ruby_tx_halt_clear(mac);
        t331_fill(RUBY_EP_TEST_HALT, 0);
    } else if (t331_word(p, "clear")) {
        ruby_tx_halt_clear(mac);
        t331_fill(RUBY_EP_TEST_CLEAR, 0);
    } else if (t331_word(p, "stop")) {
        t331_fill(RUBY_EP_TEST_STOP,
            (ruby_ep2_qmu_stop(mac) == 0) ? 0u : 5u);
    } else if (t331_word(p, "start")) {
        t331_fill(RUBY_EP_TEST_START,
            (ruby_ep2_qmu_prepare(mac) == 0) ? 0u : 5u);
    } else if (t331_word(p, "rxreset")) {
        ruby_ep2_rx_reset(mac, 1);
        t331_fill(RUBY_EP_TEST_RXRESET, 0);
    } else if (t331_word(p, "epmap")) {
        t331_epmap();
    } else if (t331_pref(p, "eptx ")) {
        t331_eptx(mac, p + 5);
    } else if (t331_pref(p, "eprx ")) {
        t331_eprx(mac, p + 5);
    } else if (t331_pref(p, "epall")) {
        t331_epall(mac, p + 5);
    } else if (t331_pref(p, "owner ")) {
        const char *q = t331_skip(p + 6);
        if (t331_word(q, "echo")) {
            ruby_usb_io_force_echo();
            t331_fill(RUBY_EP_TEST_OWNER, 0);
        } else if (t331_word(q, "tty")) {
            ruby_usb_io_force_owner(RUBY_USB_IO_TTY);
            t331_fill(RUBY_EP_TEST_OWNER, 1);
        } else if (t331_word(q, "raw")) {
            ruby_usb_io_force_owner(RUBY_USB_IO_RAW);
            t331_fill(RUBY_EP_TEST_OWNER, 2);
        } else {
            t331_fill(RUBY_EP_TEST_OWNER, 22);
        }
    } else {
        t331_fill(0, 22);
        printf("RUBY EP TEST: 0331 usage: t331 caps|stat|resetcrc|"
            "crc|conf r i g|queue n|drain ms|halt|clear|stop|start|"
            "rxreset|epmap|eptx ep len|eprx ep|epall len|"
            "owner echo|tty|raw\n");
    }
    return 1;
}

void
ruby_ep_test_vendor_read(vm_offset_t mac, uint32_t t, uint32_t wlen)
{
    ruby_ep0_send(mac, t, 0x31, (const uint8_t *)ruby_ep_test_box,
        sizeof(ruby_ep_test_box), wlen);
}

#endif /* ARM64_BOARD_CONFIG_SWEET */