#ifndef _RUBY_USB_QMU_H_
#define _RUBY_USB_QMU_H_

#include <mach/vm_types.h>
#include <sys/types.h>

/*
 * 0329a2: L3 QMU ring ownership.  GPD ring pages, physical addresses,
 * cache/GPD primitives and slot math move here verbatim from ruby_usb.c;
 * the producer/drain state machine still lives in ruby_usb.c until the
 * next slice, so this is a pure relocation.
 */

/* 0329a3: QMU register layout moved out of ruby_usb.c so the TX engine
 * can live here.  The offsets are boot-tunable; the variables stay in
 * ruby_usb.c and are exported transitionally. */
extern uint32_t ruby_tx_csr0_off;
extern uint32_t ruby_tx_csr1_off;
extern uint32_t ruby_tx_csr2_off;
extern uint32_t ruby_tq_csr_off;
extern uint32_t ruby_tq_sar_off;
extern uint32_t ruby_tx_done_bit;

#define RUBY_GPD_NUM    64
#define RUBY_GPD_DESC   16
#define RUBY_GPD_STRIDE 16
#define RUBY_GPD_RING_SZ (RUBY_GPD_NUM * RUBY_GPD_STRIDE)

#define RUBY_RX_GPD_NUM 16
#define RUBY_RX_GPD_RING_SZ (RUBY_RX_GPD_NUM * 16u)
#define RUBY_RX_PAGE_SIZE (1u << 14)
#define RUBY_RX_BUF_MAX 16384

/* QMU TX/RX queue pointer registers read by the slot math. */
extern uint32_t ruby_tq_cpr_off;
extern uint32_t ruby_tq_hiar_off;
#define TQCPR1_OFF      ruby_tq_cpr_off
#define TQHIAR1_OFF     ruby_tq_hiar_off
#define RQCPR1_OFF      ruby_rq_cpr_off
#define RQHIAR1_OFF     ruby_rq_hiar_off

/* TX GPD ring storage: ruby_gpd_ring is the slot-1 buffer; every other
 * endpoint uses its own static ring from ruby_gpd_ring_slots. */
extern uint8_t ruby_gpd_ring[];
extern uint8_t ruby_gpd_ring_slots[][RUBY_GPD_RING_SZ];
extern vm_offset_t ruby_gpd_ring_uc;
extern void *ruby_gpd_ring_alloc;
extern int ruby_dma_uc;

/*
 * 0334a/0334b: per-endpoint TX ring state and storage.  Slot 1 keeps the
 * verified BSS/UC ring; other slots get an independent static ring so
 * switching ruby_tx_ep_sel cannot inherit cursor or GPD contents.
 * Payload buffers remain shared; only one TX ring is active at a time.
 */
#define RUBY_TXQ_MAX 16
struct ruby_ep_txq {
    uint32_t enq;
    uint32_t deq;
    uint32_t inflight;
    uint8_t *ring_cpu;
    uint8_t *clean_cpu;
    uint64_t ring_pa;
    uint64_t gpd_pa[RUBY_GPD_NUM];
};
extern struct ruby_ep_txq ruby_txqs[RUBY_TXQ_MAX];
extern struct ruby_ep_txq *ruby_txq_active;
void ruby_tx_ring_select(uint32_t sel);

#define ruby_gpd_enq   (ruby_txq_active->enq)
#define ruby_gpd_deq   (ruby_txq_active->deq)
#define ruby_inflight  (ruby_txq_active->inflight)
#define ruby_gpd_ring_cpu (ruby_txq_active->ring_cpu)
#define ruby_ring_pa      (ruby_txq_active->ring_pa)
#define ruby_gpd_pa       (ruby_txq_active->gpd_pa)

#define RUBY_GPD_SLOT(i) (ruby_txq_active->ring_cpu + (i) * RUBY_GPD_STRIDE)

/* ---- EP2 bulk IN QMU log pipe (0094b) ---- */
#define TX1CSR0_OFF     ruby_tx_csr0_off
#define TX1CSR1_OFF     ruby_tx_csr1_off
#define TX1CSR2_OFF     ruby_tx_csr2_off
#define RX1CSR0_OFF     ruby_rx_csr0_off
#define RX1CSR1_OFF     ruby_rx_csr1_off
#define RX1CSR2_OFF     ruby_rx_csr2_off
#define QCR0_OFF        0x0400
#define QCR1_OFF        0x0404
#define QCR2_OFF        0x0408
#define QCR3_OFF        0x040c
#define TQCSR1_OFF      ruby_tq_csr_off
#define TQSAR1_OFF      ruby_tq_sar_off
#define RQCSR1_OFF      ruby_rq_csr_off
#define RQSAR1_OFF      ruby_rq_sar_off
#define TQERRIESR0_OFF  0x0788
#define RQERRIR0_OFF    0x07c0
#define RQERRIESR0_OFF  0x07c8
#define RQERRIR1_OFF    0x07d0
#define RQERRIESR1_OFF  0x07d8
#define QISAR0_OFF      0x0700
#define QISAR1_OFF      0x0710
#define TQERRIR0_OFF    0x0780
#define EP_RST_OFF      0x0804
#define CAP_EP0FFSZ_OFF 0x0c04
#define CAP_EPNTXFFSZ_OFF 0x0c08
#define CAP_EPNRXFFSZ_OFF 0x0c0c
#define CAP_EPINFO_OFF  0x0c10
#define TX_SENDSTALL    (1u << 21)
#define TX_SENTSTALL    (1u << 22)
#define TX_FLUSHFIFO    (1u << 20)
#define TX_FIFOEMPTY    (1u << 24)
#define TX_FIFOFULL     (1u << 25)
#define TX_TXPKTRDY     (1u << 16)
#define TX_DMAREQEN     (1u << 29)
#define TX_MPSZ_MSK     0x7ffu
/* 0292: CPU PIO window for EP1 IN (U3D_FIFO0 + 0x10, auto-increment). */
#define RUBY_TX_FIFO_OFF 0x0310
#define RUBY_TX_MPS     512u
#define RUBY_TX_GPD_MAX 16384

#define QMU_Q_START     1u
#define QMU_Q_STOP      4u
#define QMU_Q_RESUME    2u
#define QMU_Q_ACTIVE    0x8000u
#define RUBY_EP2_STOP_SPINS     1000u
#define RUBY_EP2_STOP_SPIN_US   1u
#define RUBY_EP2_RECOVER_HOLD_MS 100u
#define RX_DMAREQEN     (1u << 29)
#define RX_SLOT(x)      (((x) & 0x3fu) << 8)
#define RX_TYPE(x)      (((x) & 0x3u) << 4)
#define RX_FIFOADDR(x)  ((x) & 0x1fffu)
#define RX_FIFOSEGSIZE(x) (((x) & 0xfu) << 16)
#define QMU_RX_CS_EN_BIT    (1u << 18)
/* 0257: these were EP2 positions copied onto the EP1 RX endpoint
 * (QMU_RX_COZ(1)=BIT(16)<<1, ZLP(1)=BIT(0)<<1). */
#define QMU_RX_ZLP_BIT      (1u << 1)
#define QMU_RX_COZ_BIT      (1u << 17)
#define QMU_RX_LEN_ERR_BIT  (1u << 17)
#define QMU_RX_CS_ERR_BIT   (1u << 1)
#define QMU_RX_ZLP_ERR_BIT  (1u << 17)
#define QMU_RX_DONE_BIT     (1u << 18)
#define QMU_RX_DONE_BIT_EP1 (1u << 17) /* 0216: BIT(16)<<1 vendor */
#define RX_SENDSTALL_BIT    (1u << 21)
#define RX_SENTSTALL_BIT    (1u << 22)
#define RX_RXPKTRDY_BIT     (1u << 16)
#define QISAR1_TXQ_EMPTY    (1u << 0)
#define QISAR1_TXQ_CSERR    (1u << 1)
#define QISAR1_TXQ_LENERR   (1u << 2)
#define QISAR1_RXQ_EMPTY    (1u << 16)
#define QISAR1_RXQ_CSERR    (1u << 17)
#define QISAR1_RXQ_LENERR   (1u << 18)
#define QISAR1_RXQ_ZLPERR   (1u << 20)
/* 0197: QMU sub-enable registers (vendor U3D_QIER0/1) and routed sets. */
#define QIER0_OFF           0x0704
/* F6: direct QIER writes do not hold; enables are set via QIESR0/1. */
#define QIESR0_OFF          0x0708
#define QIESR1_OFF          0x0718
#define QIER1_OFF           0x0714
#define RUBY_QMU_TX_DONE    ruby_tx_done_bit
#define RUBY_QMU_TXQ_BITS   (QISAR1_TXQ_EMPTY | QISAR1_TXQ_CSERR | \
    QISAR1_TXQ_LENERR)
#define RUBY_QMU_RXQ_EMPTY_BITS (QISAR1_RXQ_EMPTY | QISAR1_RXQ_ZLPERR)
#define RUBY_QMU_RXQ_ERR_BITS   (QISAR1_RXQ_CSERR | QISAR1_RXQ_LENERR)
#define RUBY_QMU_QIER1_SET  (RUBY_QMU_TXQ_BITS | QISAR1_RXQ_EMPTY | \
    RUBY_QMU_RXQ_ERR_BITS | QISAR1_RXQ_ZLPERR)
#define EP_RST_RX2_BIT      (1u << 2)
#define EP_RST_RX1_BIT      (1u << 1)  /* EP1 OUT = our RX endpoint */
#define EP_RST_TX1_BIT      (1u << 17)  /* 0211: EP_RST(in, 1) = BIT(16) << 1 */

/* RX GPD ring and payload state shared with the drain path. */
extern vm_offset_t ruby_rx_gpd_ring_uc;
extern int ruby_rx_uc;
extern volatile uint32_t ruby_rx_snap_seq;
extern volatile uint32_t ruby_rx_snap_hwo;
extern volatile uint32_t ruby_rx_snap_cur;
extern uint32_t ruby_rx_snap_bad;
extern uint8_t ruby_rx_buf[RUBY_RX_GPD_NUM][RUBY_RX_BUF_MAX];
extern uint64_t ruby_rx_buf_pa[RUBY_RX_GPD_NUM];

/*
 * 0334b3: per-endpoint RX ring storage.  Slot 1 keeps the verified
 * BSS/UC page; non-default slots use an independent cached alt page.
 * Payload buffers remain shared; only one RX ring is active at a time.
 */
struct ruby_ep_rxq {
    uint32_t deq;
    int uc;
    uint8_t *ring_cpu;
    uint8_t *clean_cpu;
    uint64_t ring_pa;
    uint64_t gpd_pa[RUBY_RX_GPD_NUM];
};
extern struct ruby_ep_rxq ruby_rxqs[RUBY_TXQ_MAX];
extern struct ruby_ep_rxq *ruby_rxq_active;
void ruby_rx_ring_select(uint32_t sel);
#define ruby_rx_deq        (ruby_rxq_active->deq)
#define ruby_rx_gpd_ring_cpu (ruby_rxq_active->ring_cpu)
#define ruby_rx_ring_pa    (ruby_rxq_active->ring_pa)
#define ruby_rx_gpd_pa     (ruby_rxq_active->gpd_pa)
extern volatile uint32_t ruby_rx_ready;

/* 0334b2: RX/TX CSR and queue offsets, set by the selected endpoint. */
extern uint32_t ruby_rx_csr0_off;
extern uint32_t ruby_rx_csr1_off;
extern uint32_t ruby_rx_csr2_off;
extern uint32_t ruby_rq_csr_off;
extern uint32_t ruby_rq_sar_off;
extern uint32_t ruby_rq_cpr_off;
extern uint32_t ruby_rq_hiar_off;

uint64_t ruby_dma_pa(const void *va);
void ruby_dc_civac(const void *va, uint32_t len);
void ruby_dma_wmb(void);
void ruby_dma_mb(void);
uint8_t ruby_gpd_chksum(uint8_t *g);
void ruby_gpd_clear(uint32_t i);
uint32_t ruby_ep2_cur_slot(vm_offset_t mac);
uint64_t ruby_ep2_hwo_bits(void);
uint32_t ruby_popcount64(uint64_t v);
uint32_t ruby_ep2_ring_dist(uint32_t from, uint32_t to);
int ruby_rx_ring_setup(void);
uint32_t ruby_ep2_rx_cur_slot(vm_offset_t mac);
void ruby_rx_snapshot_update(vm_offset_t mac);

extern volatile uint32_t ruby_tx_kick_cnt;
extern volatile uint32_t ruby_tx_kick_src;
extern volatile uint32_t ruby_tx_kick_ms;
extern volatile uint32_t ruby_tx_kick_total[4];
extern uint32_t ruby_resume_vendor_cnt;
extern uint32_t ruby_busy_ticks;
extern int ruby_qisar1_w_en;
extern uint32_t ruby_flushfifo_cnt;
extern uint32_t ruby_ep2_stop_spins_last;
extern uint32_t ruby_ep2_stop_spins_max;
extern uint32_t ruby_ep2_stop_timeouts;
extern uint32_t ruby_ep2_host_seen;
extern volatile uint32_t ruby_tx_busy;
extern uint32_t ruby_ep2_start_failures;
extern int ruby_txslot;
extern uint32_t ruby_txfbase;
extern int ruby_tx_queue_started;
extern volatile uint32_t ruby_ep_ready;
extern int ruby_txeprst_en;
extern uint32_t ruby_tx_eprst_bit;
extern uint8_t ruby_tx_ep_addr;
extern uint32_t ruby_ep2_tx_restarts;
extern uint8_t ruby_tx_replay_buf[4096];
extern uint32_t ruby_tx_replay_len;
extern uint32_t ruby_tx_replay_drops;
extern uint32_t ruby_tx_reset_cnt;
extern uint32_t ruby_tx_reset_ms;
extern uint32_t ruby_tx_reset_tries;
extern uint32_t ruby_tx_progress_deq;
extern uint32_t ruby_tx_progress_ms;
extern int ruby_txbell_en;
extern uint32_t ruby_txbell_ms;
extern uint32_t ruby_txbell_cnt;
extern uint32_t ruby_txbell_last_ms;
extern int ruby_txreset_en;
extern int ruby_txsalv_en;
extern int ruby_txsoften_en;
extern uint32_t ruby_tx_softbell;
extern uint32_t ruby_tx_softnoop;
extern int ruby_txreplay_en;
extern uint32_t ruby_ep2_drain_salv;
extern int ruby_echo_en;
extern uint32_t ruby_txdone_count;
extern int ruby_qstart_keep;
extern int ruby_qmu_irq_mode;
extern volatile uint32_t ruby_qmu_txrecover_req;
extern uint32_t ruby_recoveries;
extern uint32_t ruby_ep2_recover_hold_until;
extern uint32_t ruby_ep2_recover_skipped;
extern uint32_t ruby_ep2_drain_calls;
extern uint32_t ruby_ep2_drain_freed_total;
extern uint32_t ruby_ep2_drain_max;
extern uint32_t ruby_ep2_drain_noq0;
extern uint32_t ruby_ep2_cur_bad;
extern uint32_t ruby_ep2_drain_invariant;
extern uint32_t ruby_ep2_hwo_gap;
extern uint32_t ruby_ep2_halt_clears;
extern uint8_t *ruby_bulk_buf[RUBY_GPD_NUM];

/* 0329a3: TX QMU engine (moved from ruby_usb.c). */
struct ruby_ep;
extern volatile uint32_t ruby_ms;
struct ruby_ep *ruby_ep_for_addr(uint8_t addr);
void ruby_seq(const char *ev, uint32_t a, uint32_t b);
void ruby_tx_mtr_add(uint16_t ev, uint16_t a, uint32_t b, uint32_t c);

void ruby_ep2_resume(vm_offset_t mac);
void ruby_ep2_clear_errors(vm_offset_t mac);
int  ruby_ep2_qmu_stop(vm_offset_t mac);
void ruby_ep2_ring_reset(vm_offset_t mac);
void ruby_ep2_state_reset(vm_offset_t mac);
int  ruby_ep2_qmu_prepare(vm_offset_t mac);
void ruby_ep2_tx_rebuild(vm_offset_t mac);
void ruby_tx_replay_snapshot(vm_offset_t mac);
void ruby_tx_reset_fire(vm_offset_t mac);
void ruby_txbell_poll(vm_offset_t mac);
void ruby_tx_recover_poll(vm_offset_t mac);
void ruby_ep2_recover(vm_offset_t mac);
void ruby_ep2_eprst_tx(vm_offset_t mac);
uint32_t ruby_ep2_drain(vm_offset_t mac, uint32_t q0);
void ruby_ep2_dump_gpd(vm_offset_t mac, uint32_t first, uint32_t last);
void ruby_tx_halt_clear(vm_offset_t mac);

/*
 * 0334b4: per-endpoint bring-up for the T2 batch.  ruby_ep_tx_begin()
 * selects the slot ring, resets it and programs the vendor CSR/QMU set
 * from the allocated FIFO segment; ruby_ep_tx_send() publishes one GPD
 * of <= 512 B and waits for the endpoint's QISAR0 done bit.
 */
void ruby_ep_tx_offsets(uint32_t ep);
void ruby_ep_rx_offsets(uint32_t ep);
int  ruby_ep_tx_begin(vm_offset_t mac, uint32_t ep, uint32_t fifo_addr);
int  ruby_ep_tx_send(vm_offset_t mac, uint32_t ep, const void *buf,
    uint64_t pa, uint32_t len, uint32_t ms);
int  ruby_ep_rx_begin(vm_offset_t mac, uint32_t ep, uint32_t fifo_addr);

#define RUBY_TX_SRC_PUSH    0u
#define RUBY_TX_SRC_STALL   1u
#define RUBY_TX_SRC_RECOVER 2u
#define RUBY_TX_SRC_OTHER   3u
#define RUBY_TX_MTR_SLOTS   16u
enum {
    RUBY_MTR_TX_PUSH = 1,
    RUBY_MTR_TX_DONE,
    RUBY_MTR_TX_KICK,
    RUBY_MTR_TX_STALL,
    RUBY_MTR_BULK_DUP,
    RUBY_MTR_TX_RESET,
};

extern volatile uint32_t ruby_acm_echo_head;
extern volatile uint32_t ruby_acm_echo_tail;
extern uint32_t ruby_acm_echo_dbg_rx;
extern volatile uint32_t ruby_cfg_seen;
extern uint32_t ruby_clr01_hits;
extern uint32_t ruby_clr01_reqs;
extern uint32_t ruby_cmd_len;
extern uint32_t ruby_cmd_count;
extern uint32_t ruby_cmd_errors;
extern uint32_t ruby_rx_buf_size;
extern uint32_t ruby_rx_packets;
extern uint32_t ruby_rx_bytes;
extern uint32_t ruby_rx_zlp;
extern uint32_t ruby_rx_last_len;
extern uint32_t ruby_rx_crc;
extern uint32_t ruby_rx_errors;
extern uint32_t ruby_rx_empty;
extern uint32_t ruby_rx_done_events;
extern uint32_t ruby_rx_bypasses;
extern uint32_t ruby_rx_ext_bad;
extern uint32_t ruby_rx_zlp_err;
extern uint32_t ruby_rx_stall_seen;
extern uint32_t ruby_rx_full_laps;
extern uint32_t ruby_rx_last_pkt_ms;
extern uint32_t ruby_rx_diag_ms;
extern volatile uint32_t ruby_rx_diag_req;
extern uint32_t ruby_rx_choke_latched;
extern volatile uint32_t ruby_rx_stall_dump_req;
extern volatile uint32_t ruby_rx_desync_req;
extern volatile uint32_t ruby_rx_desync_cnt;
extern uint32_t ruby_rx_desync_ms;
extern uint32_t ruby_rx_desync_log_ms;
extern int ruby_rx_skip_en;

extern uint32_t ruby_rx_slot;

/* 0329a4: RX QMU engine (moved from ruby_usb.c). */
void ruby_ep2_push_log(vm_offset_t mac);
void ruby_cmd_consume(vm_offset_t mac, const uint8_t *data, uint32_t len);
void ruby_acm_echo_enqueue(const uint8_t *data, uint32_t len);

int  ruby_ep2_rx_qmu_stop(vm_offset_t mac);
void ruby_ep2_rx_halt_clear_light(vm_offset_t mac);
uint32_t ruby_fnv1a(uint32_t h, const uint8_t *p, uint32_t n);
void ruby_ep2_rx_arm(uint32_t i);
void ruby_ep2_rx_config(vm_offset_t mac);
void ruby_ep2_rx_reset(vm_offset_t mac, uint32_t reset_counters);
void ruby_ep2_rx_recover(vm_offset_t mac);
void ruby_ep2_rx_halt_clear(vm_offset_t mac);
void ruby_ep2_rx_resume(vm_offset_t mac);
void ruby_ep2_rx_drain(vm_offset_t mac);
void ruby_ep2_rx_stall_dump(vm_offset_t mac);
void ruby_rx_mtr_add(uint16_t ev, uint16_t a, uint32_t b, uint32_t c);
void ruby_rx_mtr_dump(void);
void ruby_ep2_rx_desync_dump(vm_offset_t mac);
void ruby_ep2_rx_poll(vm_offset_t mac);

#define RUBY_FNV_OFFSET 2166136261u

#endif /* _RUBY_USB_QMU_H_ */