/*
 * 0329a2: L3 QMU ring ownership moved verbatim from ruby_usb.c.
 *
 * The GPD ring pages, their physical addresses and uncached aliases, the
 * cache/GPD primitives and the QMU slot math move here unchanged.  The
 * producer/drain state machine and every register write stay in
 * ruby_usb.c, so this slice is a pure relocation and the default build
 * must keep the 0329a behaviour.
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)

#include <sys/param.h>
#include <sys/systm.h>
#include <kern/clock.h>
#include <machine/machine_routines.h>
#include <vm/vm_kern.h>
#include <pexpert/pexpert.h>

#include "ruby_usb_ep.h"
#include "ruby_usb_io.h"
#include "ruby_usb_qmu.h"
#include "ruby_ecm.h"

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
/* Boot-tunable ring sizes still defined in ruby_usb.c. */
extern uint32_t ruby_tx_ring_n;
extern uint32_t ruby_rx_ring_n;

extern int ruby_usb_irq_kick(void);

/* Same bodies as ruby_usb.c; kept local so the moved engine does not
 * depend on static inline symbols in another translation unit. */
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

uint32_t ruby_tq_cpr_off = 0x0518;
uint32_t ruby_tq_hiar_off = 0x0484;

#define RUBY_RX_GPD_NUM 16
#define RUBY_RX_GPD_RING_SZ (RUBY_RX_GPD_NUM * 16u)
#define RUBY_RX_PAGE_SIZE (1u << 14)   /* PAGE_MAX_SHIFT: exclusive 16 KB page */

/*
 * 0299: RX GPD declared buflen is runtime (ruby_rx_buf_size, boot-arg
 * ruby_rxbuf, default 512 = wMaxPacketSize).  docs/113 pinned the
 * full-packet choke: a transfer of exactly one MPS (no short tail) never
 * settles a 16384-declared GPD (neither short-packet nor bytes==buflen),
 * so the RX queue wedged into the undocumented rqcsr=0x00078500 state.
 * 512 makes the full-packet case settle on the buflen condition; larger
 * transfers span GPDs at 512-byte granularity ? vendor mtu3_qmu.c:300
 * declares buflen = req->length the same way.  Physical slot storage
 * stays 16 KiB so ruby_rxbuf=16384 restores the 0261 behaviour for A/B.
 */
#define RUBY_RX_BUF_MAX 16384

#define RUBY_GPD_NUM    64
#define RUBY_GPD_DESC   16
/*
 * 0201: vendor mtu3 uses a contiguous 16-byte GPD ring (docs/82 item 3,
 * never tested until now).  The ring stays 64 slots = 1 KB, inside one
 * page; four GPDs now share a 64-byte cache line, which is safe because
 * the same-line neighbours of a published GPD are always in the free
 * region (64 slots - 16 in-flight) and the whole-ring clean+read at the
 * top of the push path re-loads those lines from DRAM first.
 */
#define RUBY_GPD_STRIDE 16
#define RUBY_GPD_RING_SZ (RUBY_GPD_NUM * RUBY_GPD_STRIDE)

uint8_t ruby_gpd_ring[RUBY_GPD_RING_SZ] __attribute__((aligned(4096)));
/* 0334b4: one cached ring per TX slot so the T2 batch can bring up
 * every endpoint without inheriting another slot's cursor.  Slot 1
 * keeps the verified BSS/UC ring above; the array entry is unused. */
uint8_t ruby_gpd_ring_slots[RUBY_TXQ_MAX][RUBY_GPD_RING_SZ]
    __attribute__((aligned(64)));

/*
 * One ring-state slot per endpoint.  Slot 1 is the default
 * (ruby_tx_ep_sel=1) and starts on the verified BSS ring; config
 * upgrades it to the UC alias.  Other slots get the cached alt ring.
 */
struct ruby_ep_txq ruby_txqs[RUBY_TXQ_MAX] = {
    [1] = { .ring_cpu = ruby_gpd_ring, .clean_cpu = ruby_gpd_ring },
};
struct ruby_ep_txq *ruby_txq_active = &ruby_txqs[1];

void
ruby_tx_ring_select(uint32_t sel)
{
    struct ruby_ep_txq *q;
    uint32_t i;

    if (sel >= RUBY_TXQ_MAX)
        return;
    q = &ruby_txqs[sel];
    if (sel != 1 && !q->ring_cpu) {
        q->ring_cpu = ruby_gpd_ring_slots[sel];
        q->clean_cpu = ruby_gpd_ring_slots[sel];
        q->ring_pa = ruby_dma_pa(q->ring_cpu);
        for (i = 0; i < RUBY_GPD_NUM; i++)
            q->gpd_pa[i] = ruby_dma_pa(q->ring_cpu + i * RUBY_GPD_STRIDE);
    }
    ruby_txq_active = q;
}

vm_offset_t ruby_gpd_ring_uc;
void *ruby_gpd_ring_alloc;
int ruby_dma_uc;

/*
 * 0310: RX GPD ring ownership.  ruby_rxuc=1 (default) maps the ring's own
 * PAGE_MAX_SHIFT (16 KB) BSS page as an uncached alias: the page holds the
 * 256 B ring plus explicit padding and nothing else, so the QMU keeps the
 * same physical ring address that worked in 0309 while the CPU never
 * shares a cache line with DMA.  ruby_rxuc=0 keeps the cached BSS path for
 * A/B.  All ring mutations and the diagnostic snapshot are workloop-only.
 * The 1ms EP0 thread reads the seqlock snapshot (and the read-only
 * 0xC0/0x23/24 diag may read the ring); it never mutates the ring or runs
 * dc civac on the UC alias.
 */
struct ruby_rx_gpd_page {
    uint8_t ring[RUBY_RX_GPD_RING_SZ];
    uint8_t pad[RUBY_RX_PAGE_SIZE - RUBY_RX_GPD_RING_SZ];
};
static struct ruby_rx_gpd_page ruby_rx_gpd_store
    __attribute__((aligned(RUBY_RX_PAGE_SIZE)));
/* 0334b4: one cached 256 B ring per non-default RX slot. */
static struct {
    uint8_t ring[RUBY_RX_GPD_RING_SZ];
} ruby_rx_ring_slots[RUBY_TXQ_MAX] __attribute__((aligned(64)));
#define ruby_rx_gpd_ring (ruby_rx_gpd_store.ring)
vm_offset_t ruby_rx_gpd_ring_uc;
int ruby_rx_uc = 1;
volatile uint32_t ruby_rx_snap_seq;
volatile uint32_t ruby_rx_snap_hwo;
volatile uint32_t ruby_rx_snap_cur;
uint32_t ruby_rx_snap_bad;
uint8_t ruby_rx_buf[RUBY_RX_GPD_NUM][RUBY_RX_BUF_MAX]
    __attribute__((aligned(4096)));
uint64_t ruby_rx_buf_pa[RUBY_RX_GPD_NUM];
struct ruby_ep_rxq ruby_rxqs[RUBY_TXQ_MAX] = {
    [1] = { .ring_cpu = ruby_rx_gpd_store.ring,
            .clean_cpu = ruby_rx_gpd_store.ring },
};
struct ruby_ep_rxq *ruby_rxq_active = &ruby_rxqs[1];

void
ruby_rx_ring_select(uint32_t sel)
{
    if (sel < RUBY_TXQ_MAX) {
        ruby_rxq_active = &ruby_rxqs[sel];
        /* vendor: MU3D_EP_RXCR0/1/2 and USB_QMU_RQ* strides. */
        ruby_rx_csr0_off = 0x0210 + (sel - 1) * 0x10;
        ruby_rx_csr1_off = 0x0214 + (sel - 1) * 0x10;
        ruby_rx_csr2_off = 0x0218 + (sel - 1) * 0x10;
        ruby_rq_csr_off = 0x0610 + (sel - 1) * 0x10;
        ruby_rq_sar_off = 0x0614 + (sel - 1) * 0x10;
        ruby_rq_cpr_off = 0x0618 + (sel - 1) * 0x10;
        ruby_rq_hiar_off = 0x04c4 + (sel - 1) * 4;
    }
}
volatile uint32_t ruby_rx_ready;

extern ppnum_t pmap_find_phys(pmap_t pmap, addr64_t va);
extern pmap_t kernel_pmap;

uint64_t
ruby_dma_pa(const void *va)
{
    ppnum_t pn = pmap_find_phys(kernel_pmap, (addr64_t)(uintptr_t)va);

    if (!pn)
        return 0;
    return ptoa_64(pn) + ((uintptr_t)va & (PAGE_SIZE - 1));
}

void
ruby_dc_civac(const void *va, uint32_t len)
{
    uintptr_t p = (uintptr_t)va & ~(uintptr_t)63;
    uintptr_t e = (uintptr_t)va + len;

    /* 0263: stores must reach the cache before the clean/invalidate. */
    __asm__ volatile("dsb sy" ::: "memory");
    for (; p < e; p += 64)
        __asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
}

void
ruby_dma_wmb(void)
{
    __asm__ volatile("dmb sy" ::: "memory");
}

void
ruby_dma_mb(void)
{
    __asm__ volatile("dsb sy" ::: "memory");
}

uint8_t
ruby_gpd_chksum(uint8_t *g)
{
    /*
     * 0248: vendor GPD trace (mtu3_prepare_gpd) shows dw0 byte1 = 0x00 on
     * every working ep3in/ep2out descriptor: this kernel leaves the
     * checksum byte zero (validation off).  A non-zero byte made the QMU
     * silently skip descriptors after the first one.  Match the vendor.
     */
    (void)g;
    return 0;
}

void
ruby_gpd_clear(uint32_t i)
{
    uint8_t *g = RUBY_GPD_SLOT(i);
    uint32_t k;

    for (k = 0; k < RUBY_GPD_DESC; k++)
        g[k] = 0;
}

uint32_t
ruby_ep2_cur_slot(vm_offset_t mac)
{
    uint64_t cur_pa;
    uint32_t txcpr, txhiar;

    txcpr = ruby_rd32(mac, TQCPR1_OFF);
    txhiar = ruby_rd32(mac, TQHIAR1_OFF);
    cur_pa = ((uint64_t)((txhiar >> 8) & 0xfu) << 32) | txcpr;
    if (cur_pa < ruby_ring_pa ||
        cur_pa >= ruby_ring_pa + RUBY_GPD_RING_SZ)
        return 0xffu;
    return (uint32_t)((cur_pa - ruby_ring_pa) / RUBY_GPD_STRIDE);
}

uint64_t
ruby_ep2_hwo_bits(void)
{
    uint64_t hwo = 0;
    uint32_t i;

    if (!ruby_dma_uc)
        ruby_dc_civac(ruby_txq_active->clean_cpu, RUBY_GPD_RING_SZ);
    for (i = 0; i < ruby_tx_ring_n; i++)
        if (RUBY_GPD_SLOT(i)[0] & 1u)
            hwo |= 1ull << i;
    return hwo;
}

uint32_t
ruby_popcount64(uint64_t v)
{
    uint32_t n = 0;

    while (v) {
        n += (uint32_t)(v & 1u);
        v >>= 1;
    }
    return n;
}

uint32_t
ruby_ep2_ring_dist(uint32_t from, uint32_t to)
{
    return (to + ruby_tx_ring_n - from) % ruby_tx_ring_n;
}

/*
 * 0310: set up the RX GPD ring.  ruby_rxuc=1 maps the ring's own 4 KB BSS
 * page as an uncached alias (same physical address as 0309; the ring
 * occupies the first 256 B and the tail is padding).  ruby_rxuc=0 keeps
 * the legacy cached BSS ring for zero-build A/B.  Returns 1 when
 * ruby_rx_ring_pa is valid.
 */
int
ruby_rx_ring_setup(void)
{
    struct ruby_ep_rxq *q = ruby_rxq_active;
    uint32_t sel = (uint32_t)(q - ruby_rxqs);
    int dflt = (sel == 1u);
    uint8_t *bss = dflt ? ruby_rx_gpd_store.ring :
        ruby_rx_ring_slots[sel].ring;
    void *store = dflt ? (void *)&ruby_rx_gpd_store :
        (void *)&ruby_rx_ring_slots[sel];

    q->uc = 0;
    if (dflt && ruby_rx_gpd_ring_uc) {
        uint64_t pa = ruby_dma_pa(bss);

        if (pa) {
            q->ring_pa = pa;
            q->ring_cpu = (uint8_t *)ruby_rx_gpd_ring_uc;
            q->clean_cpu = bss;
            q->uc = 1;
            printf("RUBY USB: 0334b3 rx ring sel=%u pa=0x%llx uc\n",
                sel, (unsigned long long)pa);
            return 1;
        }
        return 0;
    }
    if (dflt && ruby_rx_uc) {
        uint64_t pa = ruby_dma_pa(bss);
        vm_offset_t uc;

        if (pa && !(pa & (PAGE_SIZE - 1u))) {
            /* clean the cached alias of the whole exclusive page */
            ruby_dc_civac(store, RUBY_RX_PAGE_SIZE);
            uc = ml_io_map((vm_offset_t)pa, PAGE_SIZE);
            if (uc) {
                q->ring_pa = pa;
                q->ring_cpu = (uint8_t *)uc;
                q->clean_cpu = bss;
                q->uc = 1;
                ruby_rx_gpd_ring_uc = uc;
                printf("RUBY USB: 0334b3 rx ring sel=%u pa=0x%llx uc\n",
                    sel, (unsigned long long)pa);
                return 1;
            }
            printf("RUBY USB: 0310 rx ring uc map failed pa=0x%llx\n",
                (unsigned long long)pa);
        } else {
            printf("RUBY USB: 0310 rx ring pa bad 0x%llx\n",
                (unsigned long long)pa);
        }
        ruby_rx_uc = 0;
    }
    q->ring_cpu = bss;
    q->clean_cpu = bss;
    q->ring_pa = ruby_dma_pa(bss);
    printf("RUBY USB: 0334b3 rx ring sel=%u pa=0x%llx cached\n",
        sel, (unsigned long long)q->ring_pa);
    return q->ring_pa != 0;
}

uint32_t
ruby_ep2_rx_cur_slot(vm_offset_t mac)
{
    uint64_t cur_pa;
    uint32_t rqcpr, rqhiar;

    rqcpr = ruby_rd32(mac, RQCPR1_OFF);
    rqhiar = ruby_rd32(mac, RQHIAR1_OFF);
    cur_pa = ((uint64_t)((rqhiar >> 8) & 0xfu) << 32) | rqcpr;
    if (cur_pa < ruby_rx_ring_pa ||
        cur_pa >= ruby_rx_ring_pa + (ruby_rx_ring_n * 16u))
        return 0xffu;
    return (uint32_t)((cur_pa - ruby_rx_ring_pa) / 16u);
}

/*
 * 0310: RX ring snapshot, workloop-only.  The seqlock lets the 1ms
 * heartbeat read HWO/cur without touching the ring; a stuck odd sequence
 * is counted by the reader (ruby_rx_snap_bad).
 */
void
ruby_rx_snapshot_update(vm_offset_t mac)
{
    uint32_t i, hwo = 0, cur;

    if (!ruby_rx_ready)
        return;
    if (!ruby_rxq_active->uc)
        ruby_dc_civac(ruby_rx_gpd_ring_cpu, RUBY_RX_GPD_RING_SZ);
    for (i = 0; i < ruby_rx_ring_n; i++)
        if (ruby_rx_gpd_ring_cpu[i * 16] & 1u)
            hwo |= 1u << i;
    cur = ruby_ep2_rx_cur_slot(mac);
    ruby_rx_snap_seq++;
    __asm__ volatile("dmb sy" ::: "memory");
    ruby_rx_snap_hwo = hwo;
    ruby_rx_snap_cur = cur;
    __asm__ volatile("dmb sy" ::: "memory");
    ruby_rx_snap_seq++;
}


void
ruby_ep2_resume(vm_offset_t mac)
{
    ruby_tx_kick_cnt++;
    ruby_tx_kick_src = RUBY_TX_SRC_STALL;
    ruby_tx_kick_ms = ruby_ms;
    ruby_tx_kick_total[RUBY_TX_SRC_STALL]++;
    ruby_tx_mtr_add(RUBY_MTR_TX_KICK, RUBY_TX_SRC_STALL,
        ruby_rd32(mac, TQCSR1_OFF), ruby_inflight);
    /*
     * 0300 vendor parity (mtu3_qmu_resume): RESUME, and if the readback
     * still lacks ACTIVE, write RESUME once more.  No EP_RST, no CSR or
     * TQSAR rewrite and no Q_START on this path.
     */
    ruby_resume_vendor_cnt++;
    ruby_wr32(mac, TQCSR1_OFF, QMU_Q_RESUME);
    if (!(ruby_rd32(mac, TQCSR1_OFF) & QMU_Q_ACTIVE))
        ruby_wr32(mac, TQCSR1_OFF, QMU_Q_RESUME);
    ruby_busy_ticks = 0;
}

void
ruby_ep2_clear_errors(vm_offset_t mac)
{
    uint32_t csr = ruby_rd32(mac, TX1CSR0_OFF);
    uint32_t err;

    /* TX_SENTSTALL is W1C; TX_SENDSTALL is a control bit. */
    if (csr & (TX_SENDSTALL | TX_SENTSTALL))
        ruby_wr32(mac, TX1CSR0_OFF,
            (csr & ~(TX_SENDSTALL | TX_SENTSTALL)) | TX_SENTSTALL);

    ruby_wr32(mac, QISAR0_OFF, RUBY_QMU_TX_DONE); /* 0212: TX EP1 done */
    if (ruby_qisar1_w_en)
        ruby_wr32(mac, QISAR1_OFF,
            QISAR1_TXQ_EMPTY | QISAR1_TXQ_CSERR | QISAR1_TXQ_LENERR);

    err = ruby_rd32(mac, TQERRIR0_OFF);
    if (err)
        ruby_wr32(mac, TQERRIR0_OFF, err);
}

/*
 * Vendor/mainline stop sequence: STOP, flush the TX FIFO before and after
 * waiting for ACTIVE to clear.  MT6877 still uses the legacy 16-byte GPD;
 * only the stop/flush timing is borrowed from mainline 5aba179c34.
 */
int
ruby_ep2_qmu_stop(vm_offset_t mac)
{
    uint32_t v = ruby_rd32(mac, TQCSR1_OFF);
    uint32_t i;

    if (v & QMU_Q_ACTIVE) {
        ruby_wr32(mac, TQCSR1_OFF, QMU_Q_STOP);
        ruby_flushfifo_cnt++;
        ruby_wr32(mac, TX1CSR0_OFF,
            ruby_rd32(mac, TX1CSR0_OFF) | TX_FLUSHFIFO);
    }

    for (i = 0; i < RUBY_EP2_STOP_SPINS; i++) {
        if (!(ruby_rd32(mac, TQCSR1_OFF) & QMU_Q_ACTIVE))
            break;
        delay(RUBY_EP2_STOP_SPIN_US);
    }
    ruby_ep2_stop_spins_last = i;
    if (i > ruby_ep2_stop_spins_max)
        ruby_ep2_stop_spins_max = i;
    if (i == RUBY_EP2_STOP_SPINS) {
        ruby_ep2_stop_timeouts++;
        return -1;
    }

    ruby_flushfifo_cnt++;
    ruby_wr32(mac, TX1CSR0_OFF,
        ruby_rd32(mac, TX1CSR0_OFF) | TX_FLUSHFIFO);
    return 0;
}

void
ruby_ep2_ring_reset(vm_offset_t mac)
{
    uint32_t i;

    (void)mac;
    ruby_inflight = 0;
    ruby_gpd_enq = 0;
    ruby_gpd_deq = 0;
    ruby_ep2_host_seen = 0;
    ruby_tx_busy = 0;
    ruby_busy_ticks = 0;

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
}

/*
 * 0188/0189: clear the software ring state and the hardware TX FIFO after
 * an endpoint reset.  A host re-enumeration re-arms EP2 but used to keep
 * enq/deq/inflight from the previous session (the first IN then failed).
 * 0189 stops the QMU first: resetting the ring while it is active leaves
 * an inactive/desynced queue (tqcsr=0, drain gap/invariant counters grow).
 */
void
ruby_ep2_state_reset(vm_offset_t mac)
{
    uint32_t v, i, spins = 0;

    if (ruby_ep2_qmu_stop(mac) != 0)
        printf("RUBY USB: state reset stop timeout spins=%u timeouts=%u\n",
            ruby_ep2_stop_spins_last, ruby_ep2_stop_timeouts);
    ruby_ep2_ring_reset(mac);
    v = ruby_rd32(mac, TX1CSR0_OFF);
    ruby_flushfifo_cnt++;
    ruby_wr32(mac, TX1CSR0_OFF, v | TX_FLUSHFIFO);
    for (i = 0; i < 100; i++) {
        spins = i;
        if (ruby_rd32(mac, TX1CSR0_OFF) & TX_FIFOEMPTY)
            break;
        delay(10);
    }
    printf("RUBY USB: EP2 state reset enq=%u deq=%u inflight=%u "
        "tx0=0x%08x fifo_empty=%u spins=%u\n",
        ruby_gpd_enq, ruby_gpd_deq, ruby_inflight,
        ruby_rd32(mac, TX1CSR0_OFF),
        !!(ruby_rd32(mac, TX1CSR0_OFF) & TX_FIFOEMPTY), spins);
}

int
ruby_ep2_qmu_prepare(vm_offset_t mac)
{
    if (!ruby_ring_pa) {
        ruby_ep2_start_failures++;
        return -1;
    }

    /*
     * 0142: EP2 IN MPS 64 -> 512.  The FIFO segment already covers it:
     * TX1CSR2 SEGSIZE 9 = ilog2(512) in vendor ep_fifo_alloc semantics,
     * and a 512 B segment serves both 64 and 512 maxpacket.
     */
    ruby_wr32(mac, TX1CSR0_OFF, 512u | (1u << 29));
    ruby_wr32(mac, TX1CSR1_OFF, (uint32_t)ruby_txslot << 8);
    ruby_wr32(mac, TX1CSR2_OFF, (9u << 16) | ruby_txfbase);

    /*
     * 0235: the vendor core init enables QMU_CS16B_EN (QCR0 bit0) and
     * mtu3_qmu_start enables the per-EP checksum engines (TX bit1, RX
     * bit17).  The old note "vendor never writes QCR0" was wrong; without
     * the 16-byte mode a boot-enabled CS engine validates 32 bytes and
     * silently skips every GPD.
     */
    /* 0249: vendor runs with the CS engine off (chksum byte 0 + these
     * bits clear is the only untested vendor-aligned combination). */
    ruby_wr32(mac, QCR0_OFF, 1u);
    ruby_wr32(mac, QCR1_OFF, ruby_rd32(mac, QCR1_OFF) | 0x0006000eu);
    ruby_wr32(mac, TQERRIESR0_OFF,
        ruby_rd32(mac, TQERRIESR0_OFF) | (1u << 17) | (1u << 1));

    ruby_wr32(mac, TQSAR1_OFF, (uint32_t)ruby_ring_pa);
    ruby_wr32(mac, TQHIAR1_OFF, (uint32_t)((ruby_ring_pa >> 32) & 0xfu));

    /*
     * 0300: never Q_START an empty ring.  This mirrors the working RX
     * pattern (arm GPDs first, then START): the first prepared GPD issues
     * Q_START from the oldest pending slot.  Every stop/flush/clear lands
     * here, so the queue is re-prepared but not started until it has work.
     */
    ruby_tx_queue_started = 0;
    ruby_ep_ready = 1;
    return 0;
}

/*
 * 0121: replace the bare EP_RST with the vendor/mainline stop/flush/restart
 * sequence.  The trigger conditions are deliberately unchanged.
 */
/*
 * 0269: layered TX recovery.  The base layer mirrors mainline
 * mtu3_qmu_flush + mtu3_qmu_start (stop, flush, clear the ring, restart
 * from its base).  The EP_RST pulse stays opt-in because mainline/U-Boot/
 * LK use it only for ClearFeature.  The trigger runs from the 1 ms tick ->
 * workloop, so it does not depend on RX traffic.
 */
void
ruby_ep2_tx_rebuild(vm_offset_t mac)
{
    struct ruby_ep *txep;

    if (ruby_ep2_qmu_stop(mac) != 0) {
        printf("RUBY USB TXRESET stop timeout\n");
        return;
    }
    if (ruby_txeprst_en) {
        ruby_wr32(mac, EP_RST_OFF, ruby_tx_eprst_bit);
        ruby_wr32(mac, EP_RST_OFF, 0);
        (void)ruby_rd32(mac, EP_RST_OFF);
    }
    /*
     * 0300: vendor mtu3_qmu_flush + mtu3_qmu_start split.  The ring is
     * dropped and re-prepared from its base; the Q_START follows with the
     * first prepared GPD (ruby_ep2_qmu_prepare leaves the queue unstarted).
     */
    ruby_ep2_ring_reset(mac);
    txep = ruby_ep_for_addr(ruby_tx_ep_addr);
    if (txep) {
        lck_spin_lock(&txep->q_lock);
        txep->q_head = NULL;
        txep->q_tail = NULL;
        txep->q_depth = 0;
        lck_spin_unlock(&txep->q_lock);
    }
    (void)ruby_ep2_qmu_prepare(mac);
    ruby_ep2_tx_restarts++;
    ruby_tx_mtr_add(RUBY_MTR_TX_KICK, RUBY_TX_SRC_RECOVER,
        ruby_rd32(mac, TQCSR1_OFF), ruby_inflight);
}

/*
 * 0277: the destructive rebuild clears the ring, but the payload of GPDs
 * the QMU has not fetched is still in the slot buffers.  Copy it out
 * first so it can be replayed; bytes already inside the jammed FIFO
 * cannot be read back and stay lost (bounded by the FIFO depth).
 */
void
ruby_tx_replay_snapshot(vm_offset_t mac)
{
    uint32_t i, off = 0;
    (void)mac;

    ruby_tx_replay_len = 0;
    if (!ruby_dma_uc)
        ruby_dc_civac(ruby_txq_active->clean_cpu, RUBY_GPD_RING_SZ);
    for (i = ruby_gpd_deq; i != ruby_gpd_enq; i = (i + 1u) % ruby_tx_ring_n) {
        uint32_t len = *(volatile uint16_t *)(RUBY_GPD_SLOT(i) + 12) &
            0xfffu;
        uint32_t n;

        if (!len)
            continue;
        n = len;
        if (n > (uint32_t)sizeof(ruby_tx_replay_buf) - off) {
            ruby_tx_replay_drops +=
                n - ((uint32_t)sizeof(ruby_tx_replay_buf) - off);
            n = (uint32_t)sizeof(ruby_tx_replay_buf) - off;
        }
        if (!n)
            break;
        memcpy(ruby_tx_replay_buf + off, ruby_bulk_buf[i], n);
        off += n;
    }
    ruby_tx_replay_len = off;
}

void
ruby_tx_reset_fire(vm_offset_t mac)
{
    ruby_tx_reset_tries++;
    ruby_tx_reset_cnt++;
    ruby_tx_reset_ms = ruby_ms;
    ruby_tx_mtr_add(RUBY_MTR_TX_RESET, (uint16_t)ruby_gpd_deq,
        ruby_inflight, ruby_rd32(mac, TX1CSR0_OFF));
    printf("RUBY USB TXRESET n=%u deq=%u enq=%u inf=%u tx0=%08x "
        "tqcsr=%08x mode=%u/%u/%u\n", ruby_tx_reset_cnt,
        ruby_gpd_deq, ruby_gpd_enq, ruby_inflight,
        ruby_rd32(mac, TX1CSR0_OFF), ruby_rd32(mac, TQCSR1_OFF),
        ruby_txreset_en, ruby_txeprst_en, ruby_txreplay_en);
    if (ruby_txreplay_en && ruby_echo_en)
        ruby_tx_replay_snapshot(mac);
    ruby_ep2_tx_rebuild(mac);
}

/*
 * 0304: fast Q_START doorbell for the post-drain / FIFO-data window.
 * Only the TQCSR command bit is written; CSR0, EP_RST, the ring and
 * TQSAR are untouched.  The conditions are deliberately read-only and
 * conservative: a healthy active queue, an empty FIFO, or a pending
 * TXPKTRDY never triggers.
 */
void
ruby_txbell_poll(vm_offset_t mac)
{
    uint32_t tx0, tq, now;

    if (!ruby_txbell_en || !ruby_ep_ready)
        return;
    if (ruby_inflight == 0)
        return;
    now = ruby_ms;
    if (ruby_txbell_last_ms != 0 &&
        (uint32_t)(now - ruby_txbell_last_ms) < ruby_txbell_ms)
        return;
    tx0 = ruby_rd32(mac, TX1CSR0_OFF);
    if (tx0 & TX_TXPKTRDY)
        return;
    tq = ruby_rd32(mac, TQCSR1_OFF);
    /* 0346: the 0x18100 pseudo-ACTIVE stall (docs/197: FIFOFULL set,
     * queue claims ACTIVE, no progress) is exactly what a doorbell
     * fixes; the readback cannot veto a software-owned restart. */
    if ((tq & QMU_Q_ACTIVE) && !(tx0 & TX_FIFOFULL))
        return;
    if (tx0 & TX_FIFOEMPTY)
        return;
    ruby_wr32(mac, TQCSR1_OFF, QMU_Q_START);
    ruby_tx_queue_started = 1;
    ruby_txbell_cnt++;
    ruby_txbell_last_ms = now;
    if (ruby_txbell_cnt <= 8 || (ruby_txbell_cnt & 0x3fu) == 0)
        printf("RUBY USB: 0304 txbell n=%u tx0=%08x tq=%08x inf=%u\n",
            ruby_txbell_cnt, tx0, tq, ruby_inflight);
}

void
ruby_tx_recover_poll(vm_offset_t mac)
{
    uint32_t tx0;

    if (!ruby_txreset_en)
        return;
    tx0 = ruby_rd32(mac, TX1CSR0_OFF);
    /*
     * Two stall signatures, both read-only:
     *  0278 MAC jam: TX FIFO holds bytes while TXPKTRDY reads 0.
     *  0300 silent stop: prepared GPDs are in flight but the queue never
     *       advances (a host that is merely not reading keeps TXPKTRDY
     *       set, so a healthy queue is never rebuilt).
     */
    if (tx0 & (1u << 16))
        return;
    if (ruby_inflight == 0 && (tx0 & (1u << 24)))
        return;
    /*
     * 0346: software-state exemptions, gated by ruby_txsoften.  The
     * boot-window misfires (docs/197 s3) both read as "stall" while the
     * software state says otherwise:
     *  - idle: nothing queued (deq==enq, inflight 0) and the 0300 parked
     *    queue is the normal MAC state; a rebuild there only burns FIFO
     *    flushes between ARP frames.
     *  - pseudo-ACTIVE: FIFOFULL with the queue claiming ACTIVE is the
     *    0x18100 shape push no longer trusts; ring the doorbell first
     *    (same Q_START the 0304 txbell uses) and only let three
     *    consecutive no-op polls fall through to the destructive path.
     */
    if (ruby_txsoften_en) {
        if (ruby_inflight == 0 && ruby_gpd_deq == ruby_gpd_enq &&
            !ruby_tx_queue_started)
            return;
        if ((tx0 & (1u << 25)) && (ruby_rd32(mac, TQCSR1_OFF) &
            QMU_Q_ACTIVE) && ruby_inflight > 0) {
            if (ruby_tx_softnoop < 3) {
                ruby_tx_softnoop++;
                ruby_tx_softbell++;
                if (ruby_tx_softbell <= 8 ||
                    (ruby_tx_softbell & 0x3f) == 0)
                    printf("RUBY USB: 0346 softbell n=%u noop=%u "
                        "deq=%u enq=%u inf=%u tx0=%08x\n",
                        ruby_tx_softbell, ruby_tx_softnoop,
                        ruby_gpd_deq, ruby_gpd_enq, ruby_inflight,
                        tx0);
                ruby_wr32(mac, TQCSR1_OFF, QMU_Q_START);
                ruby_tx_queue_started = 1;
                ruby_tx_reset_ms = ruby_ms;
                ruby_tx_reset_tries = 0;
                return;
            }
            ruby_tx_softnoop = 0;
        } else {
            ruby_tx_softnoop = 0;
        }
    }
    if ((uint32_t)(ruby_ms - ruby_tx_progress_ms) < 200)
        return;
    if ((uint32_t)(ruby_ms - ruby_tx_reset_ms) < 1000)
        return;
    if (ruby_tx_reset_tries >= 5)
        return;
    if (ruby_qmu_irq_mode) {
        ruby_qmu_txrecover_req = 1;
        ruby_usb_irq_kick();
    } else {
        ruby_tx_reset_fire(mac);
    }
}

void
ruby_ep2_recover(vm_offset_t mac)
{
    uint32_t q0, q1, err, tqcsr, tx0;

    if ((int32_t)(ruby_ms - ruby_ep2_recover_hold_until) < 0) {
        ruby_ep2_recover_skipped++;
        return;
    }

    q0 = ruby_rd32(mac, QISAR0_OFF);
    q1 = ruby_rd32(mac, QISAR1_OFF);
    err = ruby_rd32(mac, TQERRIR0_OFF);
    tqcsr = ruby_rd32(mac, TQCSR1_OFF);
    tx0 = ruby_rd32(mac, TX1CSR0_OFF);
    printf("RUBY USB: EP2 recover q0=%08x q1=%08x err=%08x "
        "tqcsr=%08x tx0=%08x\n", q0, q1, err, tqcsr, tx0);

    ruby_recoveries++;
    if (ruby_ep2_qmu_stop(mac) != 0) {
        printf("RUBY USB: EP2 stop timeout spins=%u timeouts=%u\n",
            ruby_ep2_stop_spins_last, ruby_ep2_stop_timeouts);
        ruby_ep2_recover_hold_until = ruby_ms + RUBY_EP2_RECOVER_HOLD_MS;
        return;
    }

    ruby_ep2_clear_errors(mac);
    ruby_ep2_ring_reset(mac);
    if (ruby_ep2_qmu_prepare(mac) != 0) {
        printf("RUBY USB: EP2 start failed spins=%u failures=%u\n",
            ruby_ep2_stop_spins_last, ruby_ep2_start_failures);
        ruby_ep2_recover_hold_until = ruby_ms + RUBY_EP2_RECOVER_HOLD_MS;
        return;
    }

    ruby_ep2_recover_hold_until = 0;
    printf("RUBY USB: EP2 recover ok spins=%u max=%u\n",
        ruby_ep2_stop_spins_last, ruby_ep2_stop_spins_max);
}

void
ruby_ep2_eprst_tx(vm_offset_t mac)
{
    ruby_wr32(mac, EP_RST_OFF, ruby_tx_eprst_bit);
    ruby_wr32(mac, EP_RST_OFF, 0);
    (void)ruby_rd32(mac, EP_RST_OFF);
    ruby_seq("EPRST_TX", ruby_rd32(mac, TX1CSR0_OFF),
        ruby_rd32(mac, TX1CSR2_OFF));
}

/*
 * 0300: single CLEAR_FEATURE(HALT) path for the bulk IN.  Vendor parity
 * for the stall bits and the data-toggle reset (mtu3_ep_stall_set clear),
 * followed by the standard QMU queue restart: stop, drop the ring and
 * re-prepare from its base.  The Q_START follows with the next GPD.
 */
void
ruby_tx_halt_clear(vm_offset_t mac)
{
    uint32_t tx0 = ruby_rd32(mac, TX1CSR0_OFF);

    ruby_wr32(mac, TX1CSR0_OFF,
        (tx0 & ~(TX_SENDSTALL | TX_SENTSTALL)) | TX_SENTSTALL);
    ruby_wr32(mac, EP_RST_OFF, ruby_tx_eprst_bit);
    ruby_wr32(mac, EP_RST_OFF, 0);
    (void)ruby_rd32(mac, EP_RST_OFF);
    ruby_ep2_state_reset(mac);
    (void)ruby_ep2_qmu_prepare(mac);
    ruby_ep2_halt_clears++;
    ruby_busy_ticks = 0;
    printf("RUBY USB: 0300 halt_tx tx0=%08x tq=%08x inf=%u\n",
        tx0, ruby_rd32(mac, TQCSR1_OFF), ruby_inflight);
}

/*
 * Walk completed GPDs up to the QMU's current pointer, like the vendor
 * qmu_done_tx.  HWO clears when the QMU takes a GPD, so the current-GPD
 * address is what tells us how far the ring actually advanced.  A valid
 * cur is required: a guessed pointer can release a GPD still in flight.
 */
uint32_t
ruby_ep2_drain(vm_offset_t mac, uint32_t q0)
{
    uint32_t cur, freed = 0, i;
    uint64_t hwo;

    ruby_ep2_drain_calls++;
    if (ruby_inflight == 0)
        return 0;

    cur = ruby_ep2_cur_slot(mac);
    if (cur == 0xffu) {
        ruby_ep2_cur_bad++;
        return 0;
    }
    if (ruby_ep2_ring_dist(ruby_gpd_deq, cur) > ruby_inflight) {
        ruby_ep2_cur_bad++;
        return 0;
    }

    ruby_dma_mb();          /* TQCPR read complete before HWO snapshot */
    hwo = ruby_ep2_hwo_bits();
    /*
     * 0345: park salvage.  With the queue not ACTIVE, FIFO empty and the
     * GPD at deq HWO-cleared, the QMU has fetched that GPD and parked on
     * it (docs/192 n=2 shape: inf=16 tqcsr=00000000).  cur == deq then
     * makes the walk below read zero progress until the watchdog
     * rebuilds destructively.  Retire the fetched GPD inline, then
     * Q_START from the new deq so the queue moves again.
     */
    if (ruby_txsalv_en && ruby_inflight > 0 && cur == ruby_gpd_deq &&
        !(hwo & (1ull << ruby_gpd_deq)) &&
        !(ruby_rd32(mac, TQCSR1_OFF) & QMU_Q_ACTIVE) &&
        (ruby_rd32(mac, TX1CSR0_OFF) & TX_FIFOEMPTY)) {
        ruby_ep2_drain_salv++;
        if (ruby_ep2_drain_salv <= 8 || (ruby_ep2_drain_salv & 0x3f) == 0)
            printf("RUBY USB: 0345 salvage n=%u deq=%u enq=%u inf=%u "
                "tqcsr=%08x tx0=%08x\n", ruby_ep2_drain_salv,
                ruby_gpd_deq, ruby_gpd_enq, ruby_inflight,
                ruby_rd32(mac, TQCSR1_OFF),
                ruby_rd32(mac, TX1CSR0_OFF));
        ruby_tx_reset_ms = ruby_ms;      /* keep the watchdog quiet */
        /* cur == deq, so the walk below would free nothing: retire the
         * fetched GPD inline, then re-START from the new deq. */
        ruby_gpd_deq = (ruby_gpd_deq + 1u) % ruby_tx_ring_n;
        ruby_inflight--;
        ruby_txdone_count++;
        ruby_ep2_drain_freed_total++;
        ruby_tx_progress_deq = ruby_gpd_deq;
        ruby_tx_progress_ms = ruby_ms;
        ruby_tx_reset_tries = 0;
        ruby_tx_mtr_add(RUBY_MTR_TX_DONE, 1u, ruby_gpd_deq,
            ruby_rd32(mac, TQCSR1_OFF));
        if (ruby_inflight == 0 && !ruby_qstart_keep)
            ruby_tx_queue_started = 0;
        ruby_wr32(mac, TQCSR1_OFF, QMU_Q_START);
        ruby_tx_queue_started = 1;
        ruby_tx_mtr_add(RUBY_MTR_TX_KICK, RUBY_TX_SRC_RECOVER,
            ruby_rd32(mac, TQCSR1_OFF), ruby_inflight);
        return 1;
    }
    while (ruby_inflight > 0 && ruby_gpd_deq != cur) {
        i = ruby_gpd_deq;
        if (hwo & (1ull << i)) {
            ruby_ep2_hwo_gap++;
            break;
        }
        ruby_gpd_deq = (i + 1u) % ruby_tx_ring_n;
        ruby_inflight--;
        freed++;
    }

    if (freed) {
        struct ruby_ep *txep = ruby_ep_for_addr(ruby_tx_ep_addr);
        if (txep) {
            /* 0222: dequeue the burst under one lock hold, run the
             * completes AFTER the lock drops (they are currently
             * NULL, but the discipline generalizes to consumers). */
            struct ruby_req *done_reqs[64];
            uint32_t done_n = 0;
            lck_spin_lock(&txep->q_lock);
            while (txep->q_head && done_n < 64) {
                struct ruby_req *r = txep->q_head;
                txep->q_head = r->next;
                if (!txep->q_head)
                    txep->q_tail = NULL;
                txep->q_depth--;
                done_reqs[done_n++] = r;
            }
            lck_spin_unlock(&txep->q_lock);
            for (uint32_t ci = 0; ci < done_n; ci++) {
                struct ruby_req *r = done_reqs[ci];
                if (r->done)
                    r->done(r->ctx, 0);
            }
        }
        ruby_txdone_count += freed;
        ruby_ep2_drain_freed_total += freed;
        ruby_tx_progress_deq = ruby_gpd_deq;
        ruby_tx_progress_ms = ruby_ms;
        ruby_tx_reset_tries = 0;
        /*
         * 0300: once the ring drains, the QMU has no GPD left to fetch and
         * this MAC parks the queue (0272/0273: RESUME on the parked queue
         * is a no-op).  Mark the software state unstarted so the next
         * prepared GPD issues Q_START instead of a dead RESUME.
         * 0304: qstart_keep retains vendor's never-clear-started model;
         * the doorbell axis covers the parked-RESUME case.
         */
        if (ruby_inflight == 0 && !ruby_qstart_keep)
            ruby_tx_queue_started = 0;
        ruby_tx_mtr_add(RUBY_MTR_TX_DONE, (uint16_t)freed,
            cur, ruby_rd32(mac, TQCSR1_OFF));
        if (freed > ruby_ep2_drain_max)
            ruby_ep2_drain_max = freed;
        if (!(q0 & RUBY_QMU_TX_DONE))
            ruby_ep2_drain_noq0++;
    }

    if (cur == ruby_gpd_enq && ruby_inflight != 0)
        ruby_ep2_drain_invariant++;
    return freed;
}

void
ruby_ep2_dump_gpd(vm_offset_t mac, uint32_t first, uint32_t last)
{
    uint32_t i;

    printf("RUBY USB: GPD dump cur=%02x enq=%u deq=%u inflight=%u "
        "hwo=%llx tqcsr=%08x tqcpr=%08x tqerr=%08x qisar0=%08x\n",
        ruby_ep2_cur_slot(mac), ruby_gpd_enq, ruby_gpd_deq,
        ruby_inflight, (unsigned long long)ruby_ep2_hwo_bits(),
        ruby_rd32(mac, TQCSR1_OFF), ruby_rd32(mac, TQCPR1_OFF),
        ruby_rd32(mac, TQERRIR0_OFF), ruby_rd32(mac, QISAR0_OFF));
    if (!ruby_dma_uc)
        ruby_dc_civac(ruby_txq_active->clean_cpu, RUBY_GPD_RING_SZ);
    for (i = first; i <= last && i < ruby_tx_ring_n; i++) {
        volatile uint8_t *g = RUBY_GPD_SLOT(i);

        printf("RUBY USB: GPD[%02u] flag=%02x chk=%02x len=%u "
            "next=%08x buf=%08x\n", i, g[0], g[1],
            (uint32_t)(*(volatile uint16_t *)(g + 12)),
            *(volatile uint32_t *)(g + 4),
            *(volatile uint32_t *)(g + 8));
    }
}

/* 0266: read-only RX handoff probes (no behavior change). */
#define RUBY_RX_MTR_SLOTS   16u
enum {
    RUBY_RMR_DONE = 1,
    RUBY_RMR_RESUME,
    RUBY_RMR_RESTART,
    RUBY_RMR_DESYNC,
    RUBY_RMR_SKIP,
};
struct ruby_rx_mtr {
    uint32_t t;
    uint16_t ev;
    uint16_t a;
    uint32_t b;
    uint32_t c;
};
static struct ruby_rx_mtr ruby_rx_mtr[RUBY_RX_MTR_SLOTS];
static volatile uint32_t ruby_rx_mtr_idx;
volatile uint32_t ruby_rx_desync_req;
volatile uint32_t ruby_rx_desync_cnt;
uint32_t ruby_rx_desync_ms;
uint32_t ruby_rx_desync_log_ms;
int ruby_rx_skip_en;
static uint32_t ruby_rx_skip_cnt;

/*
 * 0146a-qmu: the RX QMU owns its ring just like TX.  Wait for ACTIVE to
 * clear before any EP_RST or GPD rewrite; a timeout leaves the ring alone
 * so a later rearm/config can retry instead of corrupting live DMA.
 */
int
ruby_ep2_rx_qmu_stop(vm_offset_t mac)
{
    uint32_t i;

    if (ruby_rd32(mac, RQCSR1_OFF) & QMU_Q_ACTIVE)
        ruby_wr32(mac, RQCSR1_OFF, QMU_Q_STOP);
    for (i = 0; i < RUBY_EP2_STOP_SPINS; i++) {
        if (!(ruby_rd32(mac, RQCSR1_OFF) & QMU_Q_ACTIVE))
            return 0;
        delay(RUBY_EP2_STOP_SPIN_US);
    }
    ruby_ep2_stop_timeouts++;
    if (ruby_ep2_stop_timeouts <= 3 ||
        (ruby_ep2_stop_timeouts & 0x3f) == 0)
        printf("RUBY USB: EP2 RX stop timeout timeouts=%u\n",
            ruby_ep2_stop_timeouts);
    return -1;
}

void
ruby_ep2_rx_halt_clear_light(vm_offset_t mac)
{
    uint32_t rx0 = ruby_rd32(mac, RX1CSR0_OFF);

    /*
     * 0298: CLEAR_FEATURE(ENDPOINT_HALT) on the bulk OUT (0x01).  Vendor
     * parity: W1C SENTSTALL, clear SENDSTALL, pulse EP_RST(RX1) so the
     * data toggle re-syncs.  The ring and FIFO are left untouched.
     */
    ruby_wr32(mac, RX1CSR0_OFF,
        (rx0 & ~(RX_SENDSTALL_BIT | RX_SENTSTALL_BIT)) | RX_SENTSTALL_BIT);
    ruby_wr32(mac, EP_RST_OFF, EP_RST_RX1_BIT);
    ruby_wr32(mac, EP_RST_OFF, 0);
    (void)ruby_rd32(mac, EP_RST_OFF);
    ruby_clr01_hits++;
    if (ruby_clr01_hits <= 8 || (ruby_clr01_hits & 0xffu) == 0)
        printf("RUBY USB: 0298 clr01 n=%u reqs=%u rx0=%08x rx0_now=%08x "
            "rqcsr=%08x\n", ruby_clr01_hits, ruby_clr01_reqs, rx0,
            ruby_rd32(mac, RX1CSR0_OFF), ruby_rd32(mac, RQCSR1_OFF));
}

/* ---- EP2 bulk OUT (RX), 0112 Stage A ---- */

uint32_t
ruby_fnv1a(uint32_t h, const uint8_t *p, uint32_t n)
{
    while (n--) {
        h ^= *p++;
        h *= 16777619u;
    }
    return h;
}

void
ruby_ep2_rx_arm(uint32_t i)
{
    uint8_t *g = ruby_rx_gpd_ring_cpu + i * 16;
    uint64_t next = ruby_rx_gpd_pa[(i + 1u) % ruby_rx_ring_n];
    uint64_t buf = ruby_rx_buf_pa[i];
    uint32_t k;

    /*
     * 0329a4 codegen guard: XNU runs with alignment checking on and clang
     * SLP-vectorized this 16-byte clear into an unaligned 8-byte store at
     * g+1 (observed as an unaligned data abort right after RXCFG_IN).
     * Volatile byte stores keep the moved body behavior identical.
     */
    for (k = 0; k < 16; k++)
        *(volatile uint8_t *)(g + k) = 0;
    g[0] = 1u << 7;             /* IOC; HWO is added after the checksum */
    /* 0261: dw0[31:16] holds the 16-bit buffer length. */
    /* 0299: declare the runtime GPD buflen (ruby_rxbuf, default 512). */
    g[2] = (uint8_t)(ruby_rx_buf_size & 0xffu);
    g[3] = (uint8_t)((ruby_rx_buf_size >> 8) & 0xffu);
    *(volatile uint32_t *)(g + 4) = (uint32_t)next;
    *(volatile uint32_t *)(g + 8) = (uint32_t)buf;
    g[14] = (uint8_t)(((buf >> 32) & 0xfu) |
        (((next >> 32) & 0xfu) << 4));
    g[1] = ruby_gpd_chksum(g);
    /* 0263: U-Boot 044d7003a7 - all fields must be globally visible
     * before HWO is published. */
    ruby_dma_mb();
    g[0] = (1u << 0) | (1u << 7);

    ruby_dc_civac(ruby_rx_buf[i], RUBY_RX_BUF_MAX);
    if (!ruby_rxq_active->uc) {
        ruby_dc_civac(g, 16);
        /* 0263: publish the next GPD the QMU reads after this one. */
        ruby_dc_civac(ruby_rx_gpd_ring_cpu +
            ((i + 1u) % ruby_rx_ring_n) * 16, 16);
    } else {
        /* 0310: uncached ring; publish HWO/next before the QMU sees it. */
        ruby_dma_mb();
    }
}

void
ruby_ep2_rx_config(vm_offset_t mac)
{
    uint32_t i;

    ruby_seq("RXCFG_IN", ruby_rx_ready, ruby_cfg_seen);
    if (ruby_rx_ready) {
        ruby_seq("RXCFG_SKIP", ruby_cfg_seen, 0);
        return;
    }
    /*
     * 0146a-qmu: never reprogram a queue whose old instance is still
     * active; wait for it to stop first and bail out if it does not.
     */
    if (ruby_ep2_rx_qmu_stop(mac) != 0) {
        printf("RUBY USB: EP2 RX stop timeout in config\n");
        return;
    }
    if (!ruby_rx_ring_setup()) {
        printf("RUBY USB: EP2 RX ring not mapped\n");
        return;
    }
    for (i = 0; i < ruby_rx_ring_n; i++) {
        ruby_rx_buf_pa[i] = ruby_dma_pa(ruby_rx_buf[i]);
        ruby_rx_gpd_pa[i] = ruby_rxq_active->uc ?
            ruby_rx_ring_pa + i * 16u :
            ruby_dma_pa(ruby_rx_gpd_ring_cpu + i * 16);
    }
    for (i = 0; i < ruby_rx_ring_n; i++) {
        if (!ruby_rx_buf_pa[i] || !ruby_rx_gpd_pa[i]) {
            printf("RUBY USB: EP2 RX buffers not mapped\n");
            ruby_rx_ring_pa = 0;
            return;
        }
    }

    ruby_rx_packets = 0;
    ruby_rx_bytes = 0;
    ruby_rx_zlp = 0;
    ruby_rx_last_len = 0;
    ruby_rx_crc = RUBY_FNV_OFFSET;
    ruby_rx_errors = 0;
    ruby_rx_empty = 0;
    ruby_rx_done_events = 0;
    ruby_rx_bypasses = 0;
    ruby_rx_ext_bad = 0;
    ruby_rx_zlp_err = 0;
    ruby_rx_stall_seen = 0;
    ruby_rx_deq = 0;
    ruby_cmd_len = 0;
    ruby_cmd_count = 0;
    ruby_cmd_errors = 0;

    /* 0262: RX maxp follows the descriptor (vendor ep1out maxp 512). */
    ruby_wr32(mac, RX1CSR0_OFF, 512u | RX_DMAREQEN);
    ruby_wr32(mac, RX1CSR1_OFF, RX_SLOT(ruby_rx_slot) | RX_TYPE(0));
    /* 0258: vendor RX FIFOADDR=0 (TWRP 0x00090000); 0x40 is not a 512 B unit. */
    ruby_wr32(mac, RX1CSR2_OFF, RX_FIFOADDR(0) | RX_FIFOSEGSIZE(9));
    /* 0235: RX checksum engine for EP1 (BIT(16) << 1), vendor qmu_start. */
    ruby_wr32(mac, QCR0_OFF, 1u);
    ruby_wr32(mac, QCR3_OFF,
        (ruby_rd32(mac, QCR3_OFF) & ~0x00000007u) | 0x00060000u);
    ruby_wr32(mac, RQERRIESR0_OFF, ruby_rd32(mac, RQERRIESR0_OFF) |
        QMU_RX_LEN_ERR_BIT | QMU_RX_CS_ERR_BIT);
    ruby_wr32(mac, RQERRIESR1_OFF, ruby_rd32(mac, RQERRIESR1_OFF) |
        QMU_RX_ZLP_ERR_BIT);
    ruby_wr32(mac, RQSAR1_OFF, (uint32_t)ruby_rx_ring_pa);
    ruby_wr32(mac, RQHIAR1_OFF, (uint32_t)((ruby_rx_ring_pa >> 32) & 0xfu));
    for (i = 0; i < ruby_rx_ring_n; i++)
        ruby_ep2_rx_arm(i);
    ruby_wr32(mac, RQCSR1_OFF, QMU_Q_START);
    ruby_rx_mtr_add(RUBY_RMR_RESTART, (uint16_t)ruby_rx_deq,
        ruby_rd32(mac, RQCSR1_OFF), ruby_rx_packets);
    ruby_rx_ready = 1;
    ruby_seq("RXCFG_OUT", (uint32_t)ruby_rx_ring_pa, ruby_rx_ready);
    printf("RUBY USB: EP2 RX ring uc=%d pa=0x%llx "
        "buf=0x%llx/0x%llx/0x%llx/0x%llx\n",
        ruby_rx_uc, ruby_rx_ring_pa, ruby_rx_buf_pa[0], ruby_rx_buf_pa[1],
        ruby_rx_buf_pa[2], ruby_rx_buf_pa[3]);
}

void
ruby_ep2_rx_reset(vm_offset_t mac, uint32_t reset_counters)
{
    uint32_t csr, i;

    if (!ruby_rx_ring_pa)
        return;

    if (ruby_ep2_rx_qmu_stop(mac) != 0) {
        printf("RUBY USB: EP2 RX stop timeout in reset\n");
        return;
    }
    csr = ruby_rd32(mac, RX1CSR0_OFF) &
        ~(RX_SENTSTALL_BIT | RX_RXPKTRDY_BIT);
    csr = (csr & ~RX_SENDSTALL_BIT) | RX_SENTSTALL_BIT | RX_RXPKTRDY_BIT;
    ruby_wr32(mac, RX1CSR0_OFF, csr);
    ruby_wr32(mac, EP_RST_OFF, EP_RST_RX1_BIT);
    ruby_wr32(mac, EP_RST_OFF, 0);
    ruby_seq("EPRST_RX", ruby_rd32(mac, RX1CSR0_OFF),
        ruby_rd32(mac, RQCSR1_OFF));

    /* EP_RST may reset the per-endpoint configuration; restore it before
     * re-arming the ring so every clean test starts from the same state. */
    ruby_wr32(mac, RX1CSR0_OFF, 512u | RX_DMAREQEN);
    ruby_wr32(mac, RX1CSR1_OFF, RX_SLOT(ruby_rx_slot) | RX_TYPE(0));
    ruby_wr32(mac, RX1CSR2_OFF, RX_FIFOADDR(0) | RX_FIFOSEGSIZE(9));
    /* 0235: RX checksum engine for EP1 (BIT(16) << 1), vendor qmu_start. */
    ruby_wr32(mac, QCR0_OFF, 1u);
    ruby_wr32(mac, QCR3_OFF,
        (ruby_rd32(mac, QCR3_OFF) & ~0x00000007u) | 0x00060000u);
    ruby_wr32(mac, RQERRIESR0_OFF, ruby_rd32(mac, RQERRIESR0_OFF) |
        QMU_RX_LEN_ERR_BIT | QMU_RX_CS_ERR_BIT);
    ruby_wr32(mac, RQERRIESR1_OFF, ruby_rd32(mac, RQERRIESR1_OFF) |
        QMU_RX_ZLP_ERR_BIT);
    ruby_wr32(mac, RQSAR1_OFF, (uint32_t)ruby_rx_ring_pa);
    ruby_wr32(mac, RQHIAR1_OFF, (uint32_t)((ruby_rx_ring_pa >> 32) & 0xfu));

    ruby_rx_ready = 0;
    ruby_rx_deq = 0;
    ruby_rx_stall_seen = 0;
    ruby_cmd_len = 0;
    if (reset_counters) {
        ruby_rx_packets = 0;
        ruby_rx_bytes = 0;
        ruby_rx_zlp = 0;
        ruby_rx_last_len = 0;
        ruby_rx_crc = RUBY_FNV_OFFSET;
        ruby_rx_errors = 0;
        ruby_rx_empty = 0;
        ruby_rx_done_events = 0;
        ruby_rx_bypasses = 0;
        ruby_rx_ext_bad = 0;
        ruby_rx_zlp_err = 0;
        ruby_cmd_count = 0;
        ruby_cmd_errors = 0;
    }
    for (i = 0; i < ruby_rx_ring_n; i++)
        ruby_ep2_rx_arm(i);
    ruby_wr32(mac, RQCSR1_OFF, QMU_Q_START);
    ruby_rx_mtr_add(RUBY_RMR_RESTART, (uint16_t)ruby_rx_deq,
        ruby_rd32(mac, RQCSR1_OFF), ruby_rx_packets);
    ruby_rx_ready = 1;
}

/*
 * 0146a-qmu: vendor parity for a corrupt RX GPD/queue: stop with a bounded
 * wait, clear the error latches, then reset/re-arm/start the ring.  Never
 * mark the live GPD BPS: the QMU may still own it.
 */
void
ruby_ep2_rx_recover(vm_offset_t mac)
{
    uint32_t err;

    if (ruby_ep2_rx_qmu_stop(mac) != 0)
        return;
    err = ruby_rd32(mac, RQERRIR0_OFF);
    if (err)
        ruby_wr32(mac, RQERRIR0_OFF, err);
    err = ruby_rd32(mac, RQERRIR1_OFF);
    if (err)
        ruby_wr32(mac, RQERRIR1_OFF, err);
    ruby_ep2_rx_reset(mac, 0);
}

void
ruby_ep2_rx_halt_clear(vm_offset_t mac)
{
    ruby_seq("HALT_RX", ruby_rd32(mac, RX1CSR0_OFF),
        ruby_rd32(mac, RQCSR1_OFF));
    ruby_ep2_rx_reset(mac, 0);
}

void
ruby_ep2_rx_resume(vm_offset_t mac)
{
    ruby_wr32(mac, RQCSR1_OFF, QMU_Q_RESUME);
    if (!(ruby_rd32(mac, RQCSR1_OFF) & QMU_Q_ACTIVE))
        ruby_wr32(mac, RQCSR1_OFF, QMU_Q_RESUME);
    ruby_rx_mtr_add(RUBY_RMR_RESUME, (uint16_t)ruby_rx_deq,
        ruby_rd32(mac, RQCSR1_OFF), ruby_rx_packets);
}

/* 0260: read-only RX stall snapshot.  No queue mutation. */
void
ruby_ep2_rx_stall_dump(vm_offset_t mac)
{
    uint32_t i, cur, hwo = 0;

    if (!ruby_rx_ready)
        return;
    if (!ruby_rxq_active->uc)
        ruby_dc_civac(ruby_rx_gpd_ring_cpu, RUBY_RX_GPD_RING_SZ);
    for (i = 0; i < ruby_rx_ring_n; i++)
        if (ruby_rx_gpd_ring_cpu[i * 16] & 1u)
            hwo |= 1u << i;
    cur = ruby_ep2_rx_cur_slot(mac);
    printf("RUBY USB RXSTALL pk=%u done=%u deq=%u cur=%02x rqcsr=%08x "
        "rqhiar=%08x rqcpr=%08x hwo=%04x q0=%08x q1=%08x zlperr=%u "
        "rxerr=%u sentstall=%u rqerr0=%08x rqerr1=%08x\n",
        ruby_rx_packets, ruby_rx_done_events, ruby_rx_deq, cur,
        ruby_rd32(mac, RQCSR1_OFF), ruby_rd32(mac, RQHIAR1_OFF),
        ruby_rd32(mac, RQCPR1_OFF), hwo,
        ruby_rd32(mac, QISAR0_OFF), ruby_rd32(mac, QISAR1_OFF),
        ruby_rx_zlp_err, ruby_rx_errors, ruby_rx_stall_seen,
        ruby_rd32(mac, RQERRIR0_OFF), ruby_rd32(mac, RQERRIR1_OFF));
    if (cur == 0xffu)
        return;
    for (i = 0; i < 4; i++) {
        uint32_t sl = (cur + i) % ruby_rx_ring_n;
        volatile uint8_t *g = ruby_rx_gpd_ring_cpu + sl * 16;

        printf("RUBY USB RXGPD[%02u] f=%02x c=%02x len=%u next=%08x "
            "buf=%08x\n", sl, g[0], g[1],
            (uint32_t)(*(volatile uint16_t *)(g + 12)),
            *(volatile uint32_t *)(g + 4),
            *(volatile uint32_t *)(g + 8));
    }
    for (i = 0; i < 4; i++) {
        uint32_t sl = (ruby_rx_deq + i) % ruby_rx_ring_n;
        volatile uint8_t *g = ruby_rx_gpd_ring_cpu + sl * 16;

        printf("RUBY USB RXGPDQ[%02u] f=%02x c=%02x len=%u next=%08x "
            "buf=%08x\n", sl, g[0], g[1],
            (uint32_t)(*(volatile uint16_t *)(g + 12)),
            *(volatile uint32_t *)(g + 4),
            *(volatile uint32_t *)(g + 8));
    }
}

void
ruby_rx_mtr_add(uint16_t ev, uint16_t a, uint32_t b, uint32_t c)
{
    uint32_t i = __sync_fetch_and_add(&ruby_rx_mtr_idx, 1) &
        (RUBY_RX_MTR_SLOTS - 1);
    struct ruby_rx_mtr *e = &ruby_rx_mtr[i];

    e->t = ruby_ms;
    e->ev = ev;
    e->a = a;
    e->b = b;
    e->c = c;
}

void
ruby_rx_mtr_dump(void)
{
    uint32_t i;

    printf("RUBY USB RXMTR idx=%u desync=%u\n", ruby_rx_mtr_idx,
        ruby_rx_desync_cnt);
    for (i = 0; i < RUBY_RX_MTR_SLOTS; i++) {
        struct ruby_rx_mtr *e = &ruby_rx_mtr[(ruby_rx_mtr_idx + i) &
            (RUBY_RX_MTR_SLOTS - 1)];

        if (!e->t)
            continue;
        printf("RUBY USB RXM[%02u] t=%u ev=%u a=%u b=%08x c=%08x\n",
            i, e->t, e->ev, e->a, e->b, e->c);
    }
}

void
ruby_ep2_rx_desync_dump(vm_offset_t mac)
{
    uint32_t cur = ruby_ep2_rx_cur_slot(mac);

    ruby_rx_mtr_add(RUBY_RMR_DESYNC, (uint16_t)ruby_rx_deq,
        cur, ruby_rd32(mac, RQCPR1_OFF));
    printf("RUBY USB RXDESYNC n=%u deq=%02x cur=%02x pk=%u done=%u "
        "err=%u rqcsr=%08x rqcpr=%08x rqhiar=%08x rqerr0=%08x "
        "rqerr1=%08x\n", ruby_rx_desync_cnt, ruby_rx_deq, cur,
        ruby_rx_packets, ruby_rx_done_events, ruby_rx_errors,
        ruby_rd32(mac, RQCSR1_OFF), ruby_rd32(mac, RQCPR1_OFF),
        ruby_rd32(mac, RQHIAR1_OFF), ruby_rd32(mac, RQERRIR0_OFF),
        ruby_rd32(mac, RQERRIR1_OFF));
    ruby_ep2_rx_stall_dump(mac);
    ruby_rx_mtr_dump();
}

void
ruby_ep2_rx_poll(vm_offset_t mac)
{
    uint32_t q0, q1, rxq, err;

    if (!ruby_rx_ready)
        return;

    if (ruby_rd32(mac, RX1CSR0_OFF) & RX_SENTSTALL_BIT)
        ruby_rx_stall_seen = 1;

    /*
     * 0299: choke latch.  docs/113: the full-packet wedge leaves every
     * standard error/status register at zero and only flips RXQCSR1 away
     * from 0x8000 (ACTIVE-only).  Poll for that shape and freeze the RXGPD
     * scene once (bounded prints) so the settle-moment evidence is in the
     * ring without needing a second host probe round.
     */
    {
        uint32_t rq = ruby_rd32(mac, RQCSR1_OFF);

        if (rq != 0x8000u && (rq & QMU_Q_ACTIVE)) {
            if (!ruby_rx_choke_latched) {
                ruby_rx_choke_latched++;
                if (ruby_rx_choke_latched <= 3)
                    printf("RUBY USB: 0299 rx choke rq=%08x (full-packet "
                        "settle watch)\n", rq);
                ruby_rx_stall_dump_req = 1;
            }
        } else if (rq == 0x8000u) {
            ruby_rx_choke_latched = 0;   /* queue healthy again */
        }
    }

    q1 = ruby_rd32(mac, QISAR1_OFF);
    rxq = q1 & (QISAR1_RXQ_EMPTY | QISAR1_RXQ_CSERR |
        QISAR1_RXQ_LENERR | QISAR1_RXQ_ZLPERR);
    if (rxq) {
        ruby_ep2_rx_stall_dump(mac);    /* 0261: snapshot with q1 intact */
        if (ruby_qisar1_w_en)
            ruby_wr32(mac, QISAR1_OFF, rxq);
        if (rxq & QISAR1_RXQ_EMPTY)
            ruby_rx_empty++;
        if (rxq & (QISAR1_RXQ_CSERR | QISAR1_RXQ_LENERR)) {
            err = ruby_rd32(mac, RQERRIR0_OFF);
            if (err)
                ruby_wr32(mac, RQERRIR0_OFF, err);
            ruby_rx_errors++;
            ruby_ep2_rx_recover(mac);
        }
        if (rxq & QISAR1_RXQ_ZLPERR) {
            err = ruby_rd32(mac, RQERRIR1_OFF);
            if (err)
                ruby_wr32(mac, RQERRIR1_OFF, err);
            ruby_rx_zlp_err++;
            /* A ZLP is a valid RX event; it is counted by length 0. */
        }
    }

    q0 = ruby_rd32(mac, QISAR0_OFF);
    /* 0232: EP1 RX done is BIT(16) << 1; acknowledge both done bits so the
     * QMU group line drops even if EP2's bit was enabled by the old mask. */
    if (q0 & (QMU_RX_DONE_BIT | QMU_RX_DONE_BIT_EP1)) {
        ruby_wr32(mac, QISAR0_OFF,
            q0 & (QMU_RX_DONE_BIT | QMU_RX_DONE_BIT_EP1));
        if (q0 & QMU_RX_DONE_BIT_EP1)
            ruby_rx_done_events++;
    }

    ruby_ep2_rx_drain(mac);
    ruby_rx_snapshot_update(mac);

    /*
     * 0146a-qmu: RXQ_EMPTY means the QMU ran out of GPDs and stopped.
     * The drain re-arms what completed; if the queue is still inactive,
     * resume it so the next host OUT is not NAKed forever.
     */
    /* 0247: no idle-time RX reset; the ring stays resident after config. */
}

/*
 * Bring the device back to the state it must have at the start of an
 * enumeration: address 0, EP0 armed, no configured endpoints.
 */

void
ruby_ep2_rx_drain(vm_offset_t mac)
{
    uint32_t cur, hwo = 0, i, n, len, done = 0, full_lap = 0;
    uint8_t *g;
    int raw_owner = (ruby_usb_io_owner() == RUBY_USB_IO_RAW);

    if (!ruby_rx_ready)
        return;

    if (!ruby_rxq_active->uc)
        ruby_dc_civac(ruby_rx_gpd_ring_cpu, RUBY_RX_GPD_RING_SZ);
    for (i = 0; i < ruby_rx_ring_n; i++)
        if (ruby_rx_gpd_ring_cpu[i * 16] & 1u)
            hwo |= 1u << i;

    cur = ruby_ep2_rx_cur_slot(mac);
    if (cur == 0xffu)
        return;

    /*
     * 0309: a transfer that fills exactly one ring lap makes RQCPR wrap to
     * deq.  The normal "drain up to cur" walk then sees zero completed GPDs
     * even though the QMU consumed the whole ring (HWO all clear).  Treat
     * that shape as a full lap so the completed GPDs are drained/re-armed.
     */
    full_lap = (cur == ruby_rx_deq && hwo == 0) ? 1u : 0u;
    /*
     * ruby ECM: the same shape with only the head consumed: the QMU
     * completed the GPD at deq (HWO clear), came round to it and stopped
     * there (cur == deq), while the rest of the ring is still armed. The
     * walk above would see nothing to drain and RX stayed stopped for
     * good (back-to-back Ethernet frames, rxhwo=fffe). A GPD at deq with
     * HWO clear is always a completed one (re-arming sets HWO), unless the
     * raw consumer left it unarmed on purpose.
     */
    if (!full_lap && !raw_owner && cur == ruby_rx_deq &&
        !(hwo & (1u << cur)))
        full_lap = 1u;

    /*
     * ruby ECM frame mode (EP1 owner NET, ruby_rxbuf >= 2048): every GPD
     * holds one whole Ethernet frame, and the QMU does not always complete
     * GPDs in ring order (0267). Walk the whole ring from the QMU's
     * current slot (the oldest completed GPD follows it) and take every
     * completed GPD, stepping over armed ones instead of stopping at the
     * first: the in-order walk stranded completed frames behind an armed
     * slot (deq ahead of cur, seconds of RX stall).
     */
    int frame_mode = (ruby_usb_io_owner() == RUBY_USB_IO_NET &&
        ruby_rx_buf_size >= 2048u);
    if (frame_mode)
        ruby_rx_deq = cur;

    for (n = 0; n < ruby_rx_ring_n &&
        (frame_mode || full_lap || ruby_rx_deq != cur); n++) {
        i = ruby_rx_deq;
        g = ruby_rx_gpd_ring_cpu + i * 16;
        if (hwo & (1u << i)) {
            if (frame_mode) {
                ruby_rx_deq = (i + 1u) % ruby_rx_ring_n;
                continue;
            }
            /*
             * 0267: the QMU can skip the ring head (its HWO stays set)
             * and complete later slots.  Advance past the orphaned head
             * so those completed GPDs are not stranded.  Opt-in and
             * bounded to one ring lap per drain.
             */
            uint32_t dist = (cur + ruby_rx_ring_n - ruby_rx_deq) %
                ruby_rx_ring_n;

            if (!raw_owner && ruby_rx_skip_en && dist > 0 &&
                (ruby_rd32(mac, RQCSR1_OFF) & QMU_Q_ACTIVE)) {
                ruby_rx_skip_cnt++;
                ruby_rx_mtr_add(RUBY_RMR_SKIP, (uint16_t)i, dist, hwo);
                if (ruby_rx_skip_cnt <= 3 ||
                    (ruby_rx_skip_cnt & 0x3f) == 0)
                    printf("RUBY USB RXSKIP i=%02x dist=%u hwo=%04x "
                        "deq=%u cur=%02x pk=%u skips=%u\n", i, dist,
                        hwo, ruby_rx_deq, cur, ruby_rx_packets,
                        ruby_rx_skip_cnt);
                ruby_ep2_rx_arm(i);
                ruby_rx_deq = (i + 1u) % ruby_rx_ring_n;
                continue;
            }
            break;
        }

    ruby_dc_civac(ruby_rx_buf[i], RUBY_RX_BUF_MAX);
        len = *(volatile uint16_t *)(g + 12) & 0xffffu;
        if (len > RUBY_RX_BUF_MAX)
            len = RUBY_RX_BUF_MAX;
        /* CL-0328: leave the GPD un-rearmed when the raw ring is full;
         * the QMU then NAKs the host instead of dropping bytes. */
        if (raw_owner && ruby_raw_space() < len)
            break;

        ruby_rx_packets++;
        ruby_rx_last_pkt_ms = ruby_ms;   /* 0260: stall window anchor */
        ruby_rx_bytes += len;
        if (len == 0)
            ruby_rx_zlp++;
        ruby_rx_last_len = len;
        ruby_rx_crc = ruby_fnv1a(ruby_rx_crc, ruby_rx_buf[i], len);
        if (ruby_usb_io_rx(ruby_rx_buf[i], len)) {
            /* CL-0320: tty/raw consumer owns EP1 RX. */
        } else if (ruby_echo_en) {
            /* 0231: echo data plane; host chars are not commands. */
            ruby_acm_echo_enqueue(ruby_rx_buf[i], len);
            if (ruby_acm_echo_dbg_rx < 8) {
                ruby_acm_echo_dbg_rx++;
                printf("RUBY USB ACM RX len=%u head=%u tail=%u\n",
                    len, ruby_acm_echo_head, ruby_acm_echo_tail);
            }
        } else {
            ruby_cmd_consume(mac, ruby_rx_buf[i], len);
        }

        /* The 36-bit ext bits live in dw3 for RX; the length write must not
         * clobber them.  Count a mismatch before re-arming the slot. */
        if ((g[14] & 0xfu) != ((ruby_rx_buf_pa[i] >> 32) & 0xfu) ||
            ((g[14] >> 4) & 0xfu) !=
            ((ruby_rx_gpd_pa[(i + 1u) % ruby_rx_ring_n] >> 32) & 0xfu))
            ruby_rx_ext_bad++;

        ruby_ep2_rx_arm(i);
        ruby_rx_deq = (i + 1u) % ruby_rx_ring_n;
        hwo |= 1u << i;
        done++;
        ruby_rx_mtr_add(RUBY_RMR_DONE, (uint16_t)i, len, ruby_rx_deq);
    }

    if (done) {
        /* 0263: the QMU reads the GPD at cur right after resume; make its
         * armed state visible before the doorbell (U-Boot 044d7003a7). */
        if (!ruby_rxq_active->uc)
            ruby_dc_civac(ruby_rx_gpd_ring_cpu + cur * 16, 16);
        if (full_lap) {
            ruby_rx_full_laps++;
            if (ruby_rx_full_laps <= 4)
                printf("RUBY USB: 0309 rx full lap n=%u cur=%02x done=%u "
                    "rq=%08x\n", ruby_rx_ring_n, cur, done,
                    ruby_rd32(mac, RQCSR1_OFF));
            if (!(ruby_rd32(mac, RQCSR1_OFF) & QMU_Q_ACTIVE))
                ruby_wr32(mac, RQCSR1_OFF, QMU_Q_START);
            ruby_rx_mtr_add(RUBY_RMR_RESTART, (uint16_t)ruby_rx_deq,
                ruby_rd32(mac, RQCSR1_OFF), ruby_rx_packets);
        } else {
            ruby_ep2_rx_resume(mac);
        }
    }
    /* 0231: hand the echo bytes to the TX ring right away; the QMU workloop
     * owns both ends, so this is the same-thread producer -> consumer step. */
    if (ruby_echo_en && (ruby_acm_echo_head != ruby_acm_echo_tail ||
        ruby_ecm_tx_pending()))
        ruby_ep2_push_log(mac);
}

/*
 * 0334b4 T2 per-endpoint bring-up.  Offsets follow the vendor strides
 * (mtu3 mtu3_core.c MU3D_EP_TXCR/RXCR + USB_QMU_TQ/RQ macros); the FIFO
 * segment comes from the documented allocation table.  Default EP1 keeps
 * the exact register values the verified path writes.
 */
void
ruby_ep_tx_offsets(uint32_t ep)
{
    if (ep < 1u)
        ep = 1u;
    if (ep > 8u)
        ep = 8u;
    ruby_tx_csr0_off = 0x0110 + (ep - 1u) * 0x10;
    ruby_tx_csr1_off = 0x0114 + (ep - 1u) * 0x10;
    ruby_tx_csr2_off = 0x0118 + (ep - 1u) * 0x10;
    ruby_tq_csr_off = 0x0510 + (ep - 1u) * 0x10;
    ruby_tq_sar_off = 0x0514 + (ep - 1u) * 0x10;
    ruby_tq_cpr_off = 0x0518 + (ep - 1u) * 0x10;
    ruby_tq_hiar_off = 0x0484 + (ep - 1u) * 4;
    ruby_tx_done_bit = 1u << ep;
}

void
ruby_ep_rx_offsets(uint32_t ep)
{
    if (ep < 1u)
        ep = 1u;
    if (ep > 8u)
        ep = 8u;
    ruby_rx_csr0_off = 0x0210 + (ep - 1u) * 0x10;
    ruby_rx_csr1_off = 0x0214 + (ep - 1u) * 0x10;
    ruby_rx_csr2_off = 0x0218 + (ep - 1u) * 0x10;
    ruby_rq_csr_off = 0x0610 + (ep - 1u) * 0x10;
    ruby_rq_sar_off = 0x0614 + (ep - 1u) * 0x10;
    ruby_rq_cpr_off = 0x0618 + (ep - 1u) * 0x10;
    ruby_rq_hiar_off = 0x04c4 + (ep - 1u) * 4;
}

int
ruby_ep_tx_begin(vm_offset_t mac, uint32_t ep, uint32_t fifo_addr)
{
    uint32_t i;

    ruby_ep_tx_offsets(ep);
    ruby_tx_ring_select(ep);
    if (!ruby_ring_pa)
        return 5;
    if (ruby_ep2_qmu_stop(mac) != 0)
        return 5;
    ruby_ep2_ring_reset(mac);
    for (i = 0; i < ruby_tx_ring_n; i++) {
        if (!ruby_txq_active->gpd_pa[i])
            return 5;
    }
    ruby_wr32(mac, TX1CSR0_OFF, 512u | TX_DMAREQEN);
    ruby_wr32(mac, TX1CSR1_OFF, (uint32_t)ruby_txslot << 8);
    ruby_wr32(mac, TX1CSR2_OFF, (9u << 16) | (fifo_addr >> 4));
    ruby_wr32(mac, QCR0_OFF, 1u);
    /* vendor mtu3_qmu_start: TX-ZLP per endpoint. */
    ruby_wr32(mac, QCR1_OFF, ruby_rd32(mac, QCR1_OFF) | (1u << ep));
    ruby_wr32(mac, TQERRIESR0_OFF,
        ruby_rd32(mac, TQERRIESR0_OFF) | (1u << 17) | (1u << 1));
    ruby_wr32(mac, TQSAR1_OFF, (uint32_t)ruby_ring_pa);
    ruby_wr32(mac, TQHIAR1_OFF, (uint32_t)((ruby_ring_pa >> 32) & 0xfu));
    ruby_tx_queue_started = 0;
    ruby_ep_ready = 1;
    return 0;
}

int
ruby_ep_tx_send(vm_offset_t mac, uint32_t ep, const void *buf, uint64_t pa,
    uint32_t len, uint32_t ms)
{
    struct ruby_ep_txq *q = ruby_txq_active;
    uint8_t *g = q->ring_cpu;
    uint64_t np = q->gpd_pa[1u % ruby_tx_ring_n];
    uint32_t t0, cpr0;

    if (!pa || ((pa & 0x3fu) != 0) || len == 0 || len > 512u)
        return 22;
    if (!ruby_dma_uc)
        ruby_dc_civac(buf, (len + 63u) & ~63u);
    ruby_gpd_clear(0);
    g[0] = 1u << 7;
    g[2] = (uint8_t)(((pa >> 32) & 0xfu) | (((np >> 32) & 0xfu) << 4));
    *(volatile uint32_t *)(g + 4) = (uint32_t)np;
    *(volatile uint32_t *)(g + 8) = (uint32_t)pa;
    *(volatile uint16_t *)(g + 12) = (uint16_t)(len & 0xfffu);
    /* 0249: the CS engine is off; the checksum byte stays zero. */
    g[1] = 0;
    if (!ruby_dma_uc)
        ruby_dc_civac(q->clean_cpu, RUBY_GPD_RING_SZ);
    ruby_dma_mb();

    cpr0 = ruby_rd32(mac, TQCPR1_OFF);
    q->enq = 1;
    q->inflight = 1;
    ruby_tx_queue_started = 1;
    if (!(ruby_rd32(mac, TQCSR1_OFF) & QMU_Q_ACTIVE))
        ruby_wr32(mac, TQCSR1_OFF, QMU_Q_START);

    t0 = ruby_ms;
    while ((uint32_t)(ruby_ms - t0) < ms) {
        /*
         * With rubyqmuirq=1 the 1 ms QMU path may consume and clear the
         * QISAR0 done bit first, so a moved consumer pointer is the
         * primary completion evidence; the done bit stays as fallback.
         */
        if (ruby_rd32(mac, TQCPR1_OFF) != cpr0) {
            q->deq = 1;
            q->inflight = 0;
            return 0;
        }
        if (ruby_rd32(mac, QISAR0_OFF) & (1u << ep)) {
            ruby_wr32(mac, QISAR0_OFF, 1u << ep);
            q->deq = 1;
            q->inflight = 0;
            return 0;
        }
        if (ruby_rd32(mac, TQERRIR0_OFF))
            return 5;
        delay(1000);
    }
    return 110;
}

int
ruby_ep_rx_begin(vm_offset_t mac, uint32_t ep, uint32_t fifo_addr)
{
    uint32_t i;

    ruby_ep_rx_offsets(ep);
    ruby_rx_ring_select(ep);
    if (ruby_ep2_rx_qmu_stop(mac) != 0)
        return 5;
    ruby_rx_ready = 0;
    if (!ruby_rx_ring_setup())
        return 5;
    for (i = 0; i < ruby_rx_ring_n; i++) {
        ruby_rx_buf_pa[i] = ruby_dma_pa(ruby_rx_buf[i]);
        ruby_rx_gpd_pa[i] = ruby_rxq_active->uc ?
            ruby_rx_ring_pa + i * 16u :
            ruby_dma_pa(ruby_rx_gpd_ring_cpu + i * 16);
        if (!ruby_rx_buf_pa[i] || !ruby_rx_gpd_pa[i])
            return 5;
    }
    ruby_wr32(mac, RX1CSR0_OFF, 512u | RX_DMAREQEN);
    ruby_wr32(mac, RX1CSR1_OFF, RX_SLOT(ruby_rx_slot) | RX_TYPE(0));
    ruby_wr32(mac, RX1CSR2_OFF, RX_FIFOADDR(fifo_addr >> 4) |
        RX_FIFOSEGSIZE(9));
    ruby_wr32(mac, QCR0_OFF, 1u);
    /* vendor mtu3_qmu_start: RX-COZ ("move on ZLP") per endpoint. */
    ruby_wr32(mac, QCR3_OFF,
        (ruby_rd32(mac, QCR3_OFF) & ~0x00000007u) | 0x00060000u |
        (1u << (16u + ep)));
    ruby_wr32(mac, RQERRIESR0_OFF, ruby_rd32(mac, RQERRIESR0_OFF) |
        QMU_RX_LEN_ERR_BIT | QMU_RX_CS_ERR_BIT);
    ruby_wr32(mac, RQERRIESR1_OFF, ruby_rd32(mac, RQERRIESR1_OFF) |
        QMU_RX_ZLP_ERR_BIT);
    ruby_wr32(mac, RQSAR1_OFF, (uint32_t)ruby_rx_ring_pa);
    ruby_wr32(mac, RQHIAR1_OFF, (uint32_t)((ruby_rx_ring_pa >> 32) & 0xfu));
    ruby_rx_deq = 0;
    for (i = 0; i < ruby_rx_ring_n; i++)
        ruby_ep2_rx_arm(i);
    ruby_wr32(mac, RQCSR1_OFF, QMU_Q_START);
    ruby_rx_ready = 1;
    return 0;
}

#endif /* ARM64_BOARD_CONFIG_SWEET */
