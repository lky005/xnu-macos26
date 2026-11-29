/*
 * Shared EINT0 controller for the Ruby (MT6877) board.
 *
 * The register offsets and trigger semantics come from the vendor
 * mtk-eint.c.  The HAL only writes the EINT0 MASK/SENS/POL/ACK
 * registers; it never writes GICD, PMIC, rails, clocks or the WDT.
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <libkern/libkern.h>

#include "ruby_eint.h"
#include "ruby_irq.h"
#include "ruby_hal.h"

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
extern int ruby_eint_native_ready(void);
extern int ruby_eint_native_fused(void);

#define RUBY_EINT0_PA        0x1000b000u
#define RUBY_EINT_GICD_PA    0x0c000000u
#define RUBY_EINT_REG_SIZE   0x1000u
/* MT6877: ports=7, ap_num=128 (pinctrl-mt6877.c:701).  Only the first
 * four 32-line ports exist; a child line may exceed port 0. */
#define RUBY_EINT_LINES      128u
#define RUBY_EINT_LINE_PORTS 4u
#define RUBY_EINT_PORTS      7u

#define RUBY_EINT_STA        0x000u
#define RUBY_EINT_ACK        0x040u
#define RUBY_EINT_MASK       0x080u
#define RUBY_EINT_MASK_SET   0x0c0u
#define RUBY_EINT_MASK_CLR   0x100u
#define RUBY_EINT_SENS       0x140u
#define RUBY_EINT_SENS_SET   0x180u
#define RUBY_EINT_SENS_CLR   0x1c0u
#define RUBY_EINT_POL        0x300u
#define RUBY_EINT_POL_SET    0x340u
#define RUBY_EINT_POL_CLR    0x380u
/* Per-32-line IRQ output gate to the chained GIC parent (vendor init
 * writes all ones). */
#define RUBY_EINT_DOM_EN     0x400u

#define RUBY_EINT_GICD_CTLR  0x000u
/* GIC_SPI 256 is SPI 256 -> INTID 288 -> ISENABLER[9] bit 0. */
#define RUBY_EINT_GIC_SPI256_INTID 288u
#define RUBY_EINT_GICD_ISENABLER_SPI256 0x124u
#define RUBY_EINT_GICD_ISPENDR_SPI256 0x224u
#define RUBY_EINT_GIC_SPI256_BIT \
	(1u << (RUBY_EINT_GIC_SPI256_INTID % 32u))

static inline uint32_t
ruby_eint_bit(uint32_t line)
{
	return 1u << (line & 31u);
}

static inline uint32_t
ruby_eint_off(uint32_t reg, uint32_t line)
{
	return reg + (line >> 5) * 4u;
}

static uint64_t
ruby_eint_now_ms(void)
{
	uint64_t ns = 0;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000000ULL;
}

struct ruby_eint {
	uint32_t line;
	uint32_t trigger;
	uint32_t saved_mask;
	uint32_t saved_sens;
	uint32_t saved_pol;
	uint32_t pending_count;
	uint32_t ack_count;
	uint32_t state;
	const struct ruby_eint_child *child;
	uint32_t seq;
	uint32_t isr_hits;
	uint32_t service_ok;
	uint32_t service_fail;
	uint32_t stray;
	uint32_t edge_rearm;
	uint32_t poll_seen;
	uint32_t win_start_ms;
	uint32_t win_hits;
	uint32_t win_service_base;
	uint32_t fail_streak;
	int poll_only;
	bool used;
};

static struct ruby_eint g_eint_slots[RUBY_EINT_LINES];
static vm_offset_t g_eint_base, g_gicd_base;
static lck_grp_t g_eint_lck_grp;
static lck_spin_t g_eint_lock;
static volatile int g_eint_state; /* 0 uninit, 1 init, 2 ready, 3 failed */
static bool g_eint_enabled;
static volatile uint32_t g_parent_owned;
static int g_b1_no_wakeup;
static ruby_eint_raise_fn g_raise_fn;
static void *g_raise_ctx;

#define RUBY_EINT_LOCK() \
	boolean_t _eint_irq = ml_set_interrupts_enabled(FALSE); \
	lck_spin_lock(&g_eint_lock)
#define RUBY_EINT_UNLOCK() \
	do { \
		lck_spin_unlock(&g_eint_lock); \
		ml_set_interrupts_enabled(_eint_irq); \
	} while (0)

static void
ruby_eint_gic_read(uint32_t *ctl, uint32_t *isen, uint32_t *pnd)
{
	*ctl = 0;
	*isen = 0;
	*pnd = 0;
	if (!g_gicd_base)
		return;
	*ctl = ruby_rd32(g_gicd_base, RUBY_EINT_GICD_CTLR);
	*isen = ruby_rd32(g_gicd_base, RUBY_EINT_GICD_ISENABLER_SPI256);
	*pnd = ruby_rd32(g_gicd_base, RUBY_EINT_GICD_ISPENDR_SPI256);
}

void
ruby_eint_init(void)
{
	vm_offset_t eint, gicd;
	int expected = 0;
	int v = 0;

	if (__atomic_load_n(&g_eint_state, __ATOMIC_ACQUIRE) == 2)
		return;
	if (__atomic_load_n(&g_eint_state, __ATOMIC_ACQUIRE) == 3)
		return;
	if (!__atomic_compare_exchange_n(&g_eint_state, &expected, 1, false,
	    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
		while (__atomic_load_n(&g_eint_state, __ATOMIC_ACQUIRE) == 1)
			delay(100);
		return;
	}

	lck_grp_init(&g_eint_lck_grp, "ruby_eint", LCK_GRP_ATTR_NULL);
	lck_spin_init(&g_eint_lock, &g_eint_lck_grp, LCK_ATTR_NULL);

	eint = ml_io_map(RUBY_EINT0_PA, RUBY_EINT_REG_SIZE);
	gicd = ml_io_map(RUBY_EINT_GICD_PA, RUBY_EINT_REG_SIZE);
	g_eint_base = eint;
	g_gicd_base = gicd;
	if (PE_parse_boot_argn("rubyeint", &v, sizeof(v)) && v == 1)
		g_eint_enabled = true;
	if (PE_parse_boot_argn("rubyeintb1", &v, sizeof(v)) && v == 1)
		g_b1_no_wakeup = 1;

	printf("RUBY EINT: init eint=%d gicd=%d enabled=%d b1=%d\n",
	    g_eint_base != 0, g_gicd_base != 0, g_eint_enabled,
	    g_b1_no_wakeup);
	__atomic_store_n(&g_eint_state,
	    (g_eint_base != 0 && g_gicd_base != 0) ? 2 : 3, __ATOMIC_RELEASE);
}

static void
ruby_eint_apply_trigger(struct ruby_eint *e)
{
	uint32_t bit = ruby_eint_bit(e->line);
	uint32_t sens_set = ruby_eint_off(RUBY_EINT_SENS_SET, e->line);
	uint32_t sens_clr = ruby_eint_off(RUBY_EINT_SENS_CLR, e->line);
	uint32_t pol_set = ruby_eint_off(RUBY_EINT_POL_SET, e->line);
	uint32_t pol_clr = ruby_eint_off(RUBY_EINT_POL_CLR, e->line);

	switch (e->trigger) {
	case RUBY_EINT_EDGE_FALLING:
		ruby_wr32(g_eint_base, sens_clr, bit);
		ruby_wr32(g_eint_base, pol_clr, bit);
		break;
	case RUBY_EINT_EDGE_RISING:
		ruby_wr32(g_eint_base, sens_clr, bit);
		ruby_wr32(g_eint_base, pol_set, bit);
		break;
	case RUBY_EINT_LEVEL_LOW:
		ruby_wr32(g_eint_base, sens_set, bit);
		ruby_wr32(g_eint_base, pol_clr, bit);
		break;
	case RUBY_EINT_LEVEL_HIGH:
		ruby_wr32(g_eint_base, sens_set, bit);
		ruby_wr32(g_eint_base, pol_set, bit);
		break;
	default:
		break;
	}
}

struct ruby_eint *
ruby_eint_acquire(uint32_t line, enum ruby_eint_trigger trig)
{
	struct ruby_eint *e;
	uint32_t bit, mask, ctl, isen, pnd, doff, dval;
	uint32_t saved_mask, saved_sens, saved_pol;

	ruby_eint_init();
	if (__atomic_load_n(&g_eint_state, __ATOMIC_ACQUIRE) != 2 ||
	    !g_eint_enabled || !g_eint_base || !g_gicd_base)
		return NULL;
	if (line >= RUBY_EINT_LINES ||
	    trig > RUBY_EINT_LEVEL_HIGH)
		return NULL;

	bit = ruby_eint_bit(line);
	ruby_eint_gic_read(&ctl, &isen, &pnd);
	if (ctl == 0 || ctl == 0xffffffffu || isen == 0xffffffffu ||
	    ((isen & RUBY_EINT_GIC_SPI256_BIT) &&
	    !__atomic_load_n(&g_parent_owned, __ATOMIC_ACQUIRE))) {
		printf("RUBY EINT: line=%u refused gic ctlr=%08x isen=%08x pnd=%08x\n",
		    line, ctl, isen, pnd);
		return NULL;
	}

	RUBY_EINT_LOCK();
	e = &g_eint_slots[line];
	if (e->used) {
		RUBY_EINT_UNLOCK();
		return NULL;
	}
	e->line = line;
	e->trigger = (uint32_t)trig;
	saved_mask = (ruby_rd32(g_eint_base,
	    ruby_eint_off(RUBY_EINT_MASK, line)) & bit) ? 1 : 0;
	saved_sens = (ruby_rd32(g_eint_base,
	    ruby_eint_off(RUBY_EINT_SENS, line)) & bit) ? 1 : 0;
	saved_pol = (ruby_rd32(g_eint_base,
	    ruby_eint_off(RUBY_EINT_POL, line)) & bit) ? 1 : 0;
	e->saved_mask = saved_mask;
	e->saved_sens = saved_sens;
	e->saved_pol = saved_pol;
	e->pending_count = 0;
	e->ack_count = 0;
	e->state = RUBY_EINT_RESERVED;
	e->child = NULL;
	e->seq = 0;
	e->isr_hits = 0;
	e->service_ok = 0;
	e->service_fail = 0;
	e->stray = 0;
	e->edge_rearm = 0;
	e->poll_seen = 0;
	e->win_start_ms = 0;
	e->win_hits = 0;
	e->win_service_base = 0;
	e->fail_streak = 0;
	e->poll_only = 0;

	ruby_eint_apply_trigger(e);
	ruby_wr32(g_eint_base, ruby_eint_off(RUBY_EINT_ACK, line), bit);
	doff = ruby_eint_off(RUBY_EINT_DOM_EN, line);
	dval = ruby_rd32(g_eint_base, doff);
	ruby_wr32(g_eint_base, doff, dval & ~bit);
	ruby_wr32(g_eint_base, ruby_eint_off(RUBY_EINT_MASK_CLR, line), bit);
	e->used = true;
	mask = ruby_rd32(g_eint_base,
	    ruby_eint_off(RUBY_EINT_MASK, line));
	RUBY_EINT_UNLOCK();

	printf("RUBY EINT: line=%u armed trigger=%u saved=%u/%u/%u mask=%08x\n",
	    line, (unsigned)trig, saved_mask, saved_sens, saved_pol, mask);
	return e;
}

void
ruby_eint_release(struct ruby_eint *e)
{
	uint32_t bit, doff, dval;

	if (!e)
		return;
	ruby_eint_init();
	if (__atomic_load_n(&g_eint_state, __ATOMIC_ACQUIRE) != 2 ||
	    !g_eint_base || e->line >= RUBY_EINT_LINES)
		return;
	bit = ruby_eint_bit(e->line);

	RUBY_EINT_LOCK();
	if (!e->used) {
		RUBY_EINT_UNLOCK();
		return;
	}
	doff = ruby_eint_off(RUBY_EINT_DOM_EN, e->line);
	dval = ruby_rd32(g_eint_base, doff);
	ruby_wr32(g_eint_base, doff, dval & ~bit);
	if (e->saved_mask & 1u)
		ruby_wr32(g_eint_base,
		    ruby_eint_off(RUBY_EINT_MASK_SET, e->line), bit);
	else
		ruby_wr32(g_eint_base,
		    ruby_eint_off(RUBY_EINT_MASK_CLR, e->line), bit);
	if (e->saved_sens & 1u)
		ruby_wr32(g_eint_base,
		    ruby_eint_off(RUBY_EINT_SENS_SET, e->line), bit);
	else
		ruby_wr32(g_eint_base,
		    ruby_eint_off(RUBY_EINT_SENS_CLR, e->line), bit);
	if (e->saved_pol & 1u)
		ruby_wr32(g_eint_base,
		    ruby_eint_off(RUBY_EINT_POL_SET, e->line), bit);
	else
		ruby_wr32(g_eint_base,
		    ruby_eint_off(RUBY_EINT_POL_CLR, e->line), bit);
	ruby_wr32(g_eint_base, ruby_eint_off(RUBY_EINT_ACK, e->line), bit);
	e->used = false;
	e->state = RUBY_EINT_FREE;
	e->poll_only = 0;
	e->seq++;
	RUBY_EINT_UNLOCK();
	wakeup(&e->seq);
	printf("RUBY EINT: line=%u released\n", e->line);
}

int
ruby_eint_pending(struct ruby_eint *e)
{
	uint32_t bit, sta;
	int hit = 0;

	if (!e || e->line >= RUBY_EINT_LINES)
		return 0;
	bit = ruby_eint_bit(e->line);
	RUBY_EINT_LOCK();
	if (e->used) {
		sta = ruby_rd32(g_eint_base,
		    ruby_eint_off(RUBY_EINT_STA, e->line));
		if (sta & bit) {
			e->pending_count++;
			hit = 1;
		}
	}
	RUBY_EINT_UNLOCK();
	return hit;
}

void
ruby_eint_ack(struct ruby_eint *e)
{
	uint32_t bit;

	if (!e || e->line >= RUBY_EINT_LINES)
		return;
	bit = ruby_eint_bit(e->line);
	RUBY_EINT_LOCK();
	if (e->used) {
		ruby_wr32(g_eint_base,
		    ruby_eint_off(RUBY_EINT_ACK, e->line), bit);
		e->ack_count++;
	}
	RUBY_EINT_UNLOCK();
}

uint32_t
ruby_eint_dom_read(uint32_t port)
{
	if (__atomic_load_n(&g_eint_state, __ATOMIC_ACQUIRE) != 2 ||
	    !g_eint_base || port >= RUBY_EINT_PORTS)
		return 0;
	return ruby_rd32(g_eint_base, RUBY_EINT_DOM_EN + port * 4u);
}

void
ruby_eint_dom_set(uint32_t line, int enable)
{
	uint32_t bit, off, val;

	if (line >= RUBY_EINT_LINES)
		return;
	ruby_eint_init();
	if (__atomic_load_n(&g_eint_state, __ATOMIC_ACQUIRE) != 2 ||
	    !g_eint_base)
		return;
	bit = 1u << (line & 31u);
	off = RUBY_EINT_DOM_EN + (line >> 5) * 4u;
	RUBY_EINT_LOCK();
	val = ruby_rd32(g_eint_base, off);
	val = enable ? (val | bit) : (val & ~bit);
	ruby_wr32(g_eint_base, off, val);
	RUBY_EINT_UNLOCK();
}

int
ruby_eint_safe(void)
{
	uint32_t ctl, isen, pnd;

	ruby_eint_init();
	if (__atomic_load_n(&g_eint_state, __ATOMIC_ACQUIRE) != 2 ||
	    !g_gicd_base)
		return 0;
	ruby_eint_gic_read(&ctl, &isen, &pnd);
	if (ctl == 0 || ctl == 0xffffffffu || isen == 0xffffffffu)
		return 0;
	return (isen & RUBY_EINT_GIC_SPI256_BIT) == 0 ||
	    __atomic_load_n(&g_parent_owned, __ATOMIC_ACQUIRE) != 0;
}

int
ruby_eint_read_port(uint32_t port, struct ruby_eint_port *out)
{
	if (!out || port >= RUBY_EINT_PORTS)
		return EINVAL;
	ruby_eint_init();
	if (__atomic_load_n(&g_eint_state, __ATOMIC_ACQUIRE) != 2 ||
	    !g_eint_base)
		return ENODEV;
	RUBY_EINT_LOCK();
	out->sta = ruby_rd32(g_eint_base, RUBY_EINT_STA + port * 4u);
	out->mask = ruby_rd32(g_eint_base, RUBY_EINT_MASK + port * 4u);
	out->sens = ruby_rd32(g_eint_base, RUBY_EINT_SENS + port * 4u);
	out->pol = ruby_rd32(g_eint_base, RUBY_EINT_POL + port * 4u);
	RUBY_EINT_UNLOCK();
	return 0;
}

void
ruby_eint_status(void)
{
	struct {
		uint32_t line, trigger, pending, ack, state;
		uint32_t isr, ok, fail, stray, rearm;
		int poll;
	} snap[RUBY_EINT_LINES];
	uint32_t ctl, isen, pnd;
	uint32_t sta, mask, sens, pol;
	uint32_t dom;
	uint32_t i, n = 0;

	ruby_eint_init();
	if (__atomic_load_n(&g_eint_state, __ATOMIC_ACQUIRE) != 2 ||
	    !g_eint_base) {
		printf("RUBY EINT: unavailable\n");
		return;
	}
	RUBY_EINT_LOCK();
	sta = ruby_rd32(g_eint_base, RUBY_EINT_STA);
	mask = ruby_rd32(g_eint_base, RUBY_EINT_MASK);
	sens = ruby_rd32(g_eint_base, RUBY_EINT_SENS);
	pol = ruby_rd32(g_eint_base, RUBY_EINT_POL);
	for (i = 0; i < RUBY_EINT_LINES; i++) {
		if (!g_eint_slots[i].used)
			continue;
		snap[n].line = g_eint_slots[i].line;
		snap[n].trigger = g_eint_slots[i].trigger;
		snap[n].pending = g_eint_slots[i].pending_count;
		snap[n].ack = g_eint_slots[i].ack_count;
		snap[n].state = g_eint_slots[i].state;
		snap[n].isr = g_eint_slots[i].isr_hits;
		snap[n].ok = g_eint_slots[i].service_ok;
		snap[n].fail = g_eint_slots[i].service_fail;
		snap[n].stray = g_eint_slots[i].stray;
		snap[n].rearm = g_eint_slots[i].edge_rearm;
		snap[n].poll = g_eint_slots[i].poll_only;
		n++;
	}
	RUBY_EINT_UNLOCK();
	dom = ruby_eint_dom_read(0);
	ruby_eint_gic_read(&ctl, &isen, &pnd);

	printf("RUBY EINT: enabled=%d safe=%d raw sta=%08x mask=%08x sens=%08x pol=%08x\n",
	    g_eint_enabled, ruby_eint_safe(), sta, mask, sens, pol);
	printf("RUBY EINT: dom0=%08x\n", dom);
	printf("RUBY EINT: gic ctlr=%08x isen=%08x pnd=%08x spi256=%u\n",
	    ctl, isen, pnd,
	    (isen & RUBY_EINT_GIC_SPI256_BIT) != 0);
	printf("RUBY EINT: native ready=%d fused=%d\n",
	    ruby_eint_native_ready(), ruby_eint_native_fused());
	if (n == 0) {
		printf("RUBY EINT: used=none\n");
		return;
	}
	for (i = 0; i < n; i++)
		printf("RUBY EINT: used line=%u %s trig=%u pending=%u ack=%u isr=%u ok=%u fail=%u stray=%u rearm=%u poll=%d\n",
		    snap[i].line, ruby_eint_state_name(snap[i].state),
		    snap[i].trigger, snap[i].pending, snap[i].ack,
		    snap[i].isr, snap[i].ok, snap[i].fail, snap[i].stray,
		    snap[i].rearm, snap[i].poll);
}

int
ruby_eint_selftest(uint32_t line, uint32_t ms)
{
	struct ruby_eint *e;
	uint32_t i, events = 0;

	if (ms < 100)
		ms = 100;
	if (ms > 3000)
		ms = 3000;
	e = ruby_eint_acquire(line, RUBY_EINT_EDGE_FALLING);
	if (!e) {
		printf("RUBY EINT: selftest line=%u unavailable (busy/disabled/unsafe)\n",
		    line);
		return 1;
	}
	printf("RUBY EINT: selftest line=%u start\n", line);
	for (i = 0; i < ms; i++) {
		if (ruby_eint_pending(e)) {
			printf("RUBY EINT: selftest t=%ums ack=1\n", i);
			ruby_eint_ack(e);
			events++;
			if (events >= 8)
				break;
		}
		delay(1);
	}
	ruby_eint_release(e);
	printf("RUBY EINT: selftest line=%u events=%u\n", line, events);
	return 1;
}

int
ruby_eint_line_used(uint32_t line)
{
	int used;

	if (line >= RUBY_EINT_LINES)
		return 0;
	ruby_eint_init();
	if (__atomic_load_n(&g_eint_state, __ATOMIC_ACQUIRE) != 2 ||
	    !g_eint_base)
		return 0;
	RUBY_EINT_LOCK();
	used = g_eint_slots[line].used;
	RUBY_EINT_UNLOCK();
	return used;
}

void
ruby_eint_mask(uint32_t line)
{
	uint32_t bit;

	if (line >= RUBY_EINT_LINES)
		return;
	ruby_eint_init();
	if (__atomic_load_n(&g_eint_state, __ATOMIC_ACQUIRE) != 2 ||
	    !g_eint_base)
		return;
	bit = ruby_eint_bit(line);
	RUBY_EINT_LOCK();
	if (g_eint_slots[line].used)
		ruby_wr32(g_eint_base,
		    ruby_eint_off(RUBY_EINT_MASK_SET, line), bit);
	RUBY_EINT_UNLOCK();
}

void
ruby_eint_unmask(uint32_t line)
{
	uint32_t bit;

	if (line >= RUBY_EINT_LINES)
		return;
	ruby_eint_init();
	if (__atomic_load_n(&g_eint_state, __ATOMIC_ACQUIRE) != 2 ||
	    !g_eint_base)
		return;
	bit = ruby_eint_bit(line);
	RUBY_EINT_LOCK();
	if (g_eint_slots[line].used)
		ruby_wr32(g_eint_base,
		    ruby_eint_off(RUBY_EINT_MASK_CLR, line), bit);
	RUBY_EINT_UNLOCK();
}

int
ruby_eint_isr_handle(uint32_t line)
{
	uint32_t bit, sta;
	int hit = 0;

	if (line >= RUBY_EINT_LINES)
		return 0;
	if (__atomic_load_n(&g_eint_state, __ATOMIC_ACQUIRE) != 2 ||
	    !g_eint_base)
		return 0;
	bit = ruby_eint_bit(line);
	/* Interrupt context: interrupts are already masked. */
	lck_spin_lock(&g_eint_lock);
	if (g_eint_slots[line].used) {
		sta = ruby_rd32(g_eint_base,
		    ruby_eint_off(RUBY_EINT_STA, line));
		if (sta & bit) {
			ruby_wr32(g_eint_base,
			    ruby_eint_off(RUBY_EINT_MASK_SET, line), bit);
			ruby_wr32(g_eint_base,
			    ruby_eint_off(RUBY_EINT_ACK, line), bit);
			g_eint_slots[line].pending_count++;
			g_eint_slots[line].ack_count++;
			hit = 1;
		}
	}
	lck_spin_unlock(&g_eint_lock);
	return hit;
}

const char *
ruby_eint_state_name(uint32_t state)
{
	switch (state) {
	case RUBY_EINT_FREE:
		return "free";
	case RUBY_EINT_RESERVED:
		return "reserved";
	case RUBY_EINT_ACTIVE:
		return "active";
	case RUBY_EINT_DEFERRED:
		return "deferred";
	case RUBY_EINT_STUCK:
		return "stuck";
	case RUBY_EINT_POLL_ONLY:
		return "poll";
	default:
		return "?";
	}
}

struct ruby_eint *
ruby_eint_attach(uint32_t line, enum ruby_eint_trigger trig,
    const struct ruby_eint_child *child)
{
	struct ruby_eint *e;
	uint32_t bit, doff, dval, mask, ctl, isen, pnd;
	uint32_t saved_mask, saved_sens, saved_pol;

	ruby_eint_init();
	if (__atomic_load_n(&g_eint_state, __ATOMIC_ACQUIRE) != 2 ||
	    !g_eint_enabled || !g_eint_base || !g_gicd_base)
		return NULL;
	if (line >= RUBY_EINT_LINES || trig > RUBY_EINT_LEVEL_HIGH)
		return NULL;

	bit = ruby_eint_bit(line);
	ruby_eint_gic_read(&ctl, &isen, &pnd);
	if (ctl == 0 || ctl == 0xffffffffu || isen == 0xffffffffu)
		return NULL;

	RUBY_EINT_LOCK();
	e = &g_eint_slots[line];
	if (e->used) {
		RUBY_EINT_UNLOCK();
		return NULL;
	}
	e->line = line;
	e->trigger = (uint32_t)trig;
	saved_mask = (ruby_rd32(g_eint_base,
	    ruby_eint_off(RUBY_EINT_MASK, line)) & bit) ? 1u : 0u;
	saved_sens = (ruby_rd32(g_eint_base,
	    ruby_eint_off(RUBY_EINT_SENS, line)) & bit) ? 1u : 0u;
	saved_pol = (ruby_rd32(g_eint_base,
	    ruby_eint_off(RUBY_EINT_POL, line)) & bit) ? 1u : 0u;
	e->saved_mask = saved_mask;
	e->saved_sens = saved_sens;
	e->saved_pol = saved_pol;
	e->pending_count = 0;
	e->ack_count = 0;
	e->state = RUBY_EINT_RESERVED;
	e->child = child;
	e->seq = 0;
	e->isr_hits = 0;
	e->service_ok = 0;
	e->service_fail = 0;
	e->stray = 0;
	e->edge_rearm = 0;
	e->poll_seen = 0;
	e->win_start_ms = 0;
	e->win_hits = 0;
	e->win_service_base = 0;
	e->fail_streak = 0;
	e->poll_only = 0;

	ruby_eint_apply_trigger(e);
	ruby_wr32(g_eint_base, ruby_eint_off(RUBY_EINT_ACK, line), bit);
	doff = ruby_eint_off(RUBY_EINT_DOM_EN, line);
	dval = ruby_rd32(g_eint_base, doff);
	ruby_wr32(g_eint_base, doff, dval & ~bit);
	ruby_wr32(g_eint_base, ruby_eint_off(RUBY_EINT_MASK_SET, line), bit);
	(void)ruby_rd32(g_eint_base, ruby_eint_off(RUBY_EINT_MASK, line));
	e->used = true;
	mask = ruby_rd32(g_eint_base, ruby_eint_off(RUBY_EINT_MASK, line));
	RUBY_EINT_UNLOCK();

	printf("RUBY EINT: attach line=%u trigger=%u child=%s saved=%u/%u/%u mask=%08x\n",
	    line, (unsigned)trig, child && child->name ? child->name : "-",
	    saved_mask, saved_sens, saved_pol, mask);
	return e;
}

int
ruby_eint_activate(struct ruby_eint *e)
{
	uint32_t bit, doff, dval, moff;
	int rc;

	if (!e || e->line >= RUBY_EINT_LINES)
		return EINVAL;
	ruby_eint_init();
	if (__atomic_load_n(&g_eint_state, __ATOMIC_ACQUIRE) != 2 ||
	    !g_eint_base || !e->used)
		return ENODEV;

	/* Parent start is lazy and idempotent; failure means poll-only. */
	rc = ruby_irq_parent_start();
	if (rc != 0) {
		bit = ruby_eint_bit(e->line);
		doff = ruby_eint_off(RUBY_EINT_DOM_EN, e->line);
		moff = ruby_eint_off(RUBY_EINT_MASK, e->line);
		RUBY_EINT_LOCK();
		if (e->used) {
			dval = ruby_rd32(g_eint_base, doff);
			ruby_wr32(g_eint_base, doff, dval & ~bit);
			ruby_wr32(g_eint_base,
			    ruby_eint_off(RUBY_EINT_MASK_CLR, e->line), bit);
			(void)ruby_rd32(g_eint_base, moff);
			e->state = RUBY_EINT_POLL_ONLY;
			e->poll_only = 1;
			e->seq++;
		}
		RUBY_EINT_UNLOCK();
		wakeup(&e->seq);
		printf("RUBY EINT: line=%u parent unavailable rc=%d; poll\n",
		    e->line, rc);
		return rc;
	}

	bit = ruby_eint_bit(e->line);
	doff = ruby_eint_off(RUBY_EINT_DOM_EN, e->line);
	moff = ruby_eint_off(RUBY_EINT_MASK, e->line);
	RUBY_EINT_LOCK();
	if (!e->used) {
		RUBY_EINT_UNLOCK();
		return ENODEV;
	}
	/* Clear any latch accumulated while gated, then open DOM + line. */
	ruby_wr32(g_eint_base, ruby_eint_off(RUBY_EINT_ACK, e->line), bit);
	dval = ruby_rd32(g_eint_base, doff);
	ruby_wr32(g_eint_base, doff, dval | bit);
	ruby_wr32(g_eint_base, ruby_eint_off(RUBY_EINT_MASK_CLR, e->line), bit);
	(void)ruby_rd32(g_eint_base, moff);	/* flush gates */
	dval = ruby_rd32(g_eint_base, doff);
	if ((dval & bit) == 0) {
		ruby_wr32(g_eint_base, doff, dval & ~bit);
		ruby_wr32(g_eint_base,
		    ruby_eint_off(RUBY_EINT_MASK_CLR, e->line), bit);
		(void)ruby_rd32(g_eint_base, moff);
		e->state = RUBY_EINT_POLL_ONLY;
		e->poll_only = 1;
		e->service_fail++;
		RUBY_EINT_UNLOCK();
		printf("RUBY EINT: line=%u dom readback failed; poll\n", e->line);
		return EIO;
	}
	e->state = RUBY_EINT_ACTIVE;
	e->poll_only = 0;
	e->fail_streak = 0;
	RUBY_EINT_UNLOCK();
	printf("RUBY EINT: line=%u active\n", e->line);
	return 0;
}

void
ruby_eint_deactivate(struct ruby_eint *e)
{
	uint32_t bit, doff, dval, moff;

	if (!e || e->line >= RUBY_EINT_LINES)
		return;
	ruby_eint_init();
	if (__atomic_load_n(&g_eint_state, __ATOMIC_ACQUIRE) != 2 ||
	    !g_eint_base)
		return;
	bit = ruby_eint_bit(e->line);
	doff = ruby_eint_off(RUBY_EINT_DOM_EN, e->line);
	moff = ruby_eint_off(RUBY_EINT_MASK, e->line);
	RUBY_EINT_LOCK();
	if (!e->used) {
		RUBY_EINT_UNLOCK();
		return;
	}
	ruby_wr32(g_eint_base, ruby_eint_off(RUBY_EINT_MASK_SET, e->line),
	    bit);
	ruby_wr32(g_eint_base, ruby_eint_off(RUBY_EINT_ACK, e->line), bit);
	dval = ruby_rd32(g_eint_base, doff);
	ruby_wr32(g_eint_base, doff, dval & ~bit);
	(void)ruby_rd32(g_eint_base, moff);
	e->state = RUBY_EINT_RESERVED;
	e->poll_only = 0;
	RUBY_EINT_UNLOCK();
	printf("RUBY EINT: line=%u deactivated\n", e->line);
}

void
ruby_eint_detach(struct ruby_eint *e)
{
	/* release() restores the saved pin state and frees the slot. */
	ruby_eint_release(e);
}

int
ruby_eint_wait(struct ruby_eint *e, unsigned ms)
{
	uint64_t deadline, now;
	uint32_t seen;
	boolean_t intr;

	if (!e || e->line >= RUBY_EINT_LINES)
		return 0;
	if (__atomic_load_n(&g_eint_state, __ATOMIC_ACQUIRE) != 2)
		return 0;
	if (ms == 0)
		ms = 8;
	clock_interval_to_deadline(ms, NSEC_PER_MSEC, &deadline);

	RUBY_EINT_LOCK();
	if (e->used && e->state == RUBY_EINT_DEFERRED) {
		RUBY_EINT_UNLOCK();
		return 1;	/* unserviced event already queued */
	}
	seen = e->seq;
	RUBY_EINT_UNLOCK();

	for (;;) {
		intr = ml_set_interrupts_enabled(FALSE);
		lck_spin_lock(&g_eint_lock);
		if (!e->used || e->state == RUBY_EINT_FREE) {
			lck_spin_unlock(&g_eint_lock);
			ml_set_interrupts_enabled(intr);
			return 0;
		}
		if (e->state == RUBY_EINT_DEFERRED || e->seq != seen) {
			lck_spin_unlock(&g_eint_lock);
			ml_set_interrupts_enabled(intr);
			return 1;
		}
		clock_get_uptime(&now);
		if (now >= deadline) {
			lck_spin_unlock(&g_eint_lock);
			ml_set_interrupts_enabled(intr);
			return 0;
		}
		assert_wait_deadline(&e->seq, THREAD_UNINT, deadline);
		lck_spin_unlock(&g_eint_lock);
		ml_set_interrupts_enabled(intr);
		thread_block(THREAD_CONTINUE_NULL);
	}
}

int
ruby_eint_service_done(struct ruby_eint *e, int ok, int source_clear)
{
	uint32_t bit, doff, dval, moff;
	int recover = 0;

	if (!e || e->line >= RUBY_EINT_LINES)
		return 0;
	bit = ruby_eint_bit(e->line);
	doff = ruby_eint_off(RUBY_EINT_DOM_EN, e->line);
	moff = ruby_eint_off(RUBY_EINT_MASK, e->line);
	RUBY_EINT_LOCK();
	if (!e->used || e->state != RUBY_EINT_DEFERRED) {
		RUBY_EINT_UNLOCK();
		return 0;
	}
	if (ok && source_clear) {
		/* No bottom-half ACK: an edge latched during service must
		 * survive and re-trigger the parent after MASK_CLR. */
		ruby_wr32(g_eint_base,
		    ruby_eint_off(RUBY_EINT_MASK_CLR, e->line), bit);
		(void)ruby_rd32(g_eint_base, moff);
		e->state = RUBY_EINT_ACTIVE;
		e->service_ok++;
		e->fail_streak = 0;
	} else {
		/*
		 * Drop the dirty frame but keep the pin armed.  The DOM is
		 * never closed and the line never goes STUCK/POLL_ONLY on a
		 * read failure; the pending STA/next edge retries.
		 */
		dval = ruby_rd32(g_eint_base, doff);
		ruby_wr32(g_eint_base, doff, dval | bit);
		ruby_wr32(g_eint_base,
		    ruby_eint_off(RUBY_EINT_MASK_CLR, e->line), bit);
		(void)ruby_rd32(g_eint_base, moff);
		e->state = RUBY_EINT_ACTIVE;
		e->poll_only = 0;
		e->service_fail++;
		e->fail_streak++;
		if (e->fail_streak >= 8) {
			e->fail_streak = 0;
			recover = 1;
		}
	}
	RUBY_EINT_UNLOCK();
	return recover;
}

int
ruby_eint_active(struct ruby_eint *e)
{
	int r;

	if (!e || e->line >= RUBY_EINT_LINES)
		return 0;
	RUBY_EINT_LOCK();
	r = e->used && e->state == RUBY_EINT_ACTIVE;
	RUBY_EINT_UNLOCK();
	return r;
}

int
ruby_eint_deferred(struct ruby_eint *e)
{
	int r;

	if (!e || e->line >= RUBY_EINT_LINES)
		return 0;
	RUBY_EINT_LOCK();
	r = e->used && e->state == RUBY_EINT_DEFERRED;
	RUBY_EINT_UNLOCK();
	return r;
}

int
ruby_eint_poll_only(struct ruby_eint *e)
{
	int r;

	if (!e || e->line >= RUBY_EINT_LINES)
		return 0;
	RUBY_EINT_LOCK();
	r = e->used && (e->poll_only || e->state == RUBY_EINT_STUCK ||
	    e->state == RUBY_EINT_POLL_ONLY);
	RUBY_EINT_UNLOCK();
	return r;
}

void
ruby_eint_force_poll(struct ruby_eint *e)
{
	uint32_t bit, doff, dval, moff;

	if (!e || e->line >= RUBY_EINT_LINES)
		return;
	bit = ruby_eint_bit(e->line);
	doff = ruby_eint_off(RUBY_EINT_DOM_EN, e->line);
	moff = ruby_eint_off(RUBY_EINT_MASK, e->line);
	RUBY_EINT_LOCK();
	if (e->used && e->state != RUBY_EINT_FREE) {
		dval = ruby_rd32(g_eint_base, doff);
		ruby_wr32(g_eint_base, doff, dval & ~bit);
		ruby_wr32(g_eint_base,
		    ruby_eint_off(RUBY_EINT_MASK_CLR, e->line), bit);
		(void)ruby_rd32(g_eint_base, moff);
		e->state = RUBY_EINT_POLL_ONLY;
		e->poll_only = 1;
		e->service_fail++;
		e->seq++;
	}
	RUBY_EINT_UNLOCK();
	wakeup(&e->seq);
}

int
ruby_eint_demux_isr(void)
{
	uint32_t port, sta, bit, line, wake[RUBY_EINT_LINE_PORTS] = { 0 };
	uint64_t now;
	struct ruby_eint *e;
	ruby_eint_raise_fn raise;
	void *raise_ctx;
	int handled = 0, p;

	if (__atomic_load_n(&g_eint_state, __ATOMIC_ACQUIRE) != 2 ||
	    !g_eint_base)
		return 0;
	now = ruby_eint_now_ms();

	lck_spin_lock(&g_eint_lock);
	for (port = 0; port < RUBY_EINT_LINE_PORTS; port++) {
		sta = ruby_rd32(g_eint_base, RUBY_EINT_STA + port * 4u);
		while (sta != 0) {
			bit = __builtin_ctz(sta);
			sta &= ~(1u << bit);
			line = port * 32u + bit;
			e = &g_eint_slots[line];

			/* Close the gate, clear the latch, flush APB before
			 * the parent EOI can observe a still-high line. */
			ruby_wr32(g_eint_base,
			    RUBY_EINT_MASK_SET + port * 4u, 1u << bit);
			ruby_wr32(g_eint_base,
			    RUBY_EINT_ACK + port * 4u, 1u << bit);
			(void)ruby_rd32(g_eint_base,
			    RUBY_EINT_MASK + port * 4u);
			handled++;

			if (!e->used || e->state != RUBY_EINT_ACTIVE) {
				e->stray++;
				continue;
			}

			e->state = RUBY_EINT_DEFERRED;
			e->isr_hits++;
			if (ruby_rd32(g_eint_base,
			    RUBY_EINT_STA + port * 4u) & (1u << bit))
				e->edge_rearm++;
			e->seq++;
			wake[port] |= 1u << bit;

			if (e->win_start_ms == 0 ||
			    now - e->win_start_ms >= 20) {
				e->win_start_ms = (uint32_t)now;
				e->win_hits = 0;
				e->win_service_base = e->service_ok;
			}
			e->win_hits++;
		}
	}
	lck_spin_unlock(&g_eint_lock);

	raise = __atomic_load_n(&g_raise_fn, __ATOMIC_ACQUIRE);
	raise_ctx = g_raise_ctx;
	for (p = 0; p < (int)RUBY_EINT_LINE_PORTS; p++) {
		uint32_t w = wake[p];
		while (w != 0) {
			uint32_t b = __builtin_ctz(w);
			line = p * 32u + b;
			w &= ~(1u << b);
			if (raise) {
				raise(line, raise_ctx);
			} else if (!g_b1_no_wakeup) {
				wakeup(&g_eint_slots[line].seq);
			}
		}
	}
	return handled;
}

void
ruby_eint_all_poll_only(void)
{
	uint32_t i, bit, doff, dval;

	if (__atomic_load_n(&g_eint_state, __ATOMIC_ACQUIRE) != 2 ||
	    !g_eint_base)
		return;
	lck_spin_lock(&g_eint_lock);
	for (i = 0; i < RUBY_EINT_LINES; i++) {
		struct ruby_eint *e = &g_eint_slots[i];

		if (!e->used)
			continue;
		bit = ruby_eint_bit(i);
		doff = ruby_eint_off(RUBY_EINT_DOM_EN, i);
		dval = ruby_rd32(g_eint_base, doff);
		ruby_wr32(g_eint_base, doff, dval & ~bit);
		ruby_wr32(g_eint_base,
		    ruby_eint_off(RUBY_EINT_MASK_CLR, i), bit);
		(void)ruby_rd32(g_eint_base, ruby_eint_off(RUBY_EINT_MASK, i));
		e->state = RUBY_EINT_POLL_ONLY;
		e->poll_only = 1;
		e->seq++;
	}
	lck_spin_unlock(&g_eint_lock);
	if (!g_b1_no_wakeup) {
		for (i = 0; i < RUBY_EINT_LINES; i++) {
			if (g_eint_slots[i].used)
				wakeup(&g_eint_slots[i].seq);
		}
	}
}

void
ruby_eint_set_parent_owned(int owned)
{
	__atomic_store_n(&g_parent_owned, owned != 0 ? 1u : 0u,
	    __ATOMIC_RELEASE);
}

void
ruby_eint_set_raise_handler(ruby_eint_raise_fn fn, void *ctx)
{
	if (fn) {
		g_raise_ctx = ctx;
		__atomic_store_n(&g_raise_fn, fn, __ATOMIC_RELEASE);
	} else {
		__atomic_store_n(&g_raise_fn, NULL, __ATOMIC_RELEASE);
		g_raise_ctx = NULL;
	}
}

int
ruby_eint_b1_mode(void)
{
	return g_b1_no_wakeup;
}

#endif /* ARM64_BOARD_CONFIG_SWEET */
