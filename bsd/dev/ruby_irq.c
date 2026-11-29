/*
 * Ruby (MT6877) GIC SPI288 parent-interrupt driver.
 *
 * The kernel's GICv3 init and the generic SPI dispatch already exist in
 * pexpert/arm/pe_fiq.c and osfmk/arm64/sleh.c.  This module owns the
 * chained EINT parent only: it checks the ATF secure view, enables the
 * SPI and forwards every assertion to the EINT demux.  No touch logic
 * lives here any more; children register with ruby_eint.c (0165).
 *
 * ruby_irq_status() is read-only.  The parent starts lazily from the
 * first child activation (rubyeintirq=1 by default; rubyeintpoll=1 or
 * rubyeintirq=0 keeps every child in polling mode).  rubyirq=1 remains
 * an explicit debug override for the "irq arm" command.
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <kern/clock.h>
#include <kern/cpu_data.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <IOKit/IOInterrupts.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <libkern/libkern.h>

#include "ruby_eint.h"
#include "ruby_irq.h"
#include "ruby_hal.h"
#include "ruby_gic.h"

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
extern int ruby_eint_native_ready(void);
extern int ruby_eint_native_enable(int on);
extern int ruby_eint_native_fused(void);

#define RUBY_IRQ_GICD_PA      0x0c000000u
#define RUBY_IRQ_GICD_SIZE    0x10000u
#define RUBY_IRQ_PRIO         0xa0u

#define GICD_CTLR             0x0000u
#define GICD_TYPER            0x0004u
#define GICD_IIDR             0x0008u
#define GICD_IGROUPR9         0x00a4u
#define GICD_ISENABLER9       0x0124u
#define GICD_ICENABLER9       0x01a4u
#define GICD_ISPENDR9         0x0224u
#define GICD_ISACTIVER9       0x0324u
#define GICD_IPRIORITY_288    0x0520u
#define GICD_ICFGR_288        0x0c48u
#define GICD_IROUTER_288      0x6900u

#define GICD_CTLR_RWP         0x80000000u
#define GICD_CTLR_ARE_NS      0x10u
#define GICD_CTLR_GRP1NS      0x2u

/* MTK_SIP_SMC_CMD(0x201): ATF returns the secure GIC view of one INTID. */
#define RUBY_IRQ_SMC_GIC_DUMP 0xc2000201u

/* Parent state: 0 stopped, 1 starting, 2 running, 3 failed. */
static vm_offset_t g_gicd;
static lck_grp_t g_irq_lck_grp;
static lck_spin_t g_irq_lock;
static volatile int g_irq_state;    /* GICD init: 0/1/2/3 */
static volatile int g_parent_state; /* 0/1/2/3 */
static int g_parent_gate = 1;       /* rubyeintirq, default on */
static int g_force_poll;            /* rubyeintpoll */
static int g_legacy_parent;         /* rubyeintlegacy */

static volatile uint32_t g_parent_isr;
static volatile uint32_t g_parent_spurious;
static volatile uint32_t g_parent_nopending;
static volatile uint32_t g_fatal;

static uint32_t g_saved_prio;
static uint32_t g_saved_icfgr;
static uint32_t g_saved_enable9;
static uint64_t g_saved_router;

static uint64_t
ruby_rd64(uintptr_t base, uint32_t off)
{
	uint64_t v = *(volatile uint64_t *)(base + off);
	__asm__ volatile("dmb oshld" ::: "memory");
	return v;
}

static void
ruby_wr64(uintptr_t base, uint32_t off, uint64_t val)
{
	__asm__ volatile("dmb oshst" ::: "memory");
	*(volatile uint64_t *)(base + off) = val;
	__asm__ volatile("dsb osh" ::: "memory");
}

static void
ruby_irq_init(void)
{
	int expected = 0;
	int v = 0;

	if (__atomic_load_n(&g_irq_state, __ATOMIC_ACQUIRE) == 2)
		return;
	if (__atomic_load_n(&g_irq_state, __ATOMIC_ACQUIRE) == 3)
		return;
	if (!__atomic_compare_exchange_n(&g_irq_state, &expected, 1, false,
	    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
		while (__atomic_load_n(&g_irq_state, __ATOMIC_ACQUIRE) == 1)
			delay(100);
		return;
	}

	lck_grp_init(&g_irq_lck_grp, "ruby_irq", LCK_GRP_ATTR_NULL);
	lck_spin_init(&g_irq_lock, &g_irq_lck_grp, LCK_ATTR_NULL);
	g_gicd = ml_io_map(RUBY_IRQ_GICD_PA, RUBY_IRQ_GICD_SIZE);
	if (PE_parse_boot_argn("rubyeintirq", &v, sizeof(v)))
		g_parent_gate = v;
	if (PE_parse_boot_argn("rubyeintpoll", &v, sizeof(v)) && v == 1)
		g_force_poll = 1;
	if (PE_parse_boot_argn("rubyirq", &v, sizeof(v)) && v == 1)
		g_parent_gate = 1;	/* explicit debug override */
	if (PE_parse_boot_argn("rubyeintlegacy", &v, sizeof(v)) && v == 1)
		g_legacy_parent = 1;

	printf("RUBY IRQ: init gicd=%d gate=%d force_poll=%d legacy=%d\n",
	    g_gicd != 0, g_parent_gate, g_force_poll, g_legacy_parent);
	__atomic_store_n(&g_irq_state, g_gicd ? 2 : 3, __ATOMIC_RELEASE);
}

int
ruby_irq_parent_running(void)
{
	return __atomic_load_n(&g_parent_state, __ATOMIC_ACQUIRE) == 2;
}

static uint64_t
ruby_irq_route(uint64_t mpidr)
{
	return ruby_gic_mpidr_to_irouter(mpidr);
}

/*
 * The secure monitor must tell us the group: with GICD_CTLR.DS=0 the NS
 * view of GICD_IGROUPR is RAZ/WI and cannot be used to adjudicate.
 */
static long
ruby_irq_smc_dump(uint32_t intid, uint64_t *raw)
{
	register uint64_t x0 __asm__("x0") = RUBY_IRQ_SMC_GIC_DUMP;
	register uint64_t x1 __asm__("x1") = intid;

	__asm__ volatile(
	    "mov x2, xzr\n\t"
	    "mov x3, xzr\n\t"
	    "mov x4, xzr\n\t"
	    "mov x5, xzr\n\t"
	    "mov x6, xzr\n\t"
	    "mov x7, xzr\n\t"
	    "smc #0\n\t"
	    : "+r"(x0), "+r"(x1)
	    :
	    : "x2", "x3", "x4", "x5", "x6", "x7", "x8", "x9", "x10",
	      "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
	*raw = x0;
	return (long)x0;
}

static int
ruby_irq_rwp(void)
{
	int i;

	for (i = 0; i < 1000; i++) {
		if ((ruby_rd32(g_gicd, GICD_CTLR) & GICD_CTLR_RWP) == 0)
			return 0;
		delay(1);
	}
	return 1;
}

/*
 * Start the chained parent.  Lines stay gated (DOM=0, MASK=1) and are
 * opened only by ruby_eint_activate() after the child clears its source.
 */
int
ruby_irq_parent_start(void)
{
	int expected = 0;
	uint32_t ctlr, sre, igrpen1, pmr, prio, cfg, en9;
	uint64_t smc = 0, mpidr, route;
	long smc_rc;

	ruby_irq_init();
	ruby_eint_init();
	if (__atomic_load_n(&g_irq_state, __ATOMIC_ACQUIRE) != 2)
		return ENODEV;
	if (g_force_poll || g_parent_gate != 1) {
		printf("RUBY IRQ: parent disabled (gate=%d poll=%d)\n",
		    g_parent_gate, g_force_poll);
		return EPERM;
	}
	if (__atomic_load_n(&g_fatal, __ATOMIC_ACQUIRE) != 0) {
		printf("RUBY IRQ: parent fused; polling only until reboot\n");
		return EPERM;
	}
	for (;;) {
		int st = __atomic_load_n(&g_parent_state, __ATOMIC_ACQUIRE);

		if (st == 2)
			return 0;
		if (st == 1)
			return EBUSY;
		expected = st;
		if (__atomic_compare_exchange_n(&g_parent_state, &expected, 1,
		    false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
			break;
	}

	if (!g_legacy_parent) {
		if (!ruby_eint_native_ready()) {
			printf("RUBY IRQ: native parent unavailable; poll\n");
			__atomic_store_n(&g_parent_state, 3, __ATOMIC_RELEASE);
			return ENODEV;
		}
		if (ruby_eint_native_fused()) {
			printf("RUBY IRQ: native parent fused; poll\n");
			__atomic_store_n(&g_parent_state, 3, __ATOMIC_RELEASE);
			return EPERM;
		}
		if (!ruby_eint_b1_mode()) {
			printf("RUBY IRQ: native parent needs b1; poll\n");
			__atomic_store_n(&g_parent_state, 3, __ATOMIC_RELEASE);
			return EPERM;
		}
		ctlr = ruby_rd32(g_gicd, GICD_CTLR);
		sre = (uint32_t)__builtin_arm_rsr64("ICC_SRE_EL1");
		igrpen1 = (uint32_t)__builtin_arm_rsr64("ICC_IGRPEN1_EL1");
		pmr = (uint32_t)__builtin_arm_rsr64("ICC_PMR_EL1");
		if ((ctlr & (GICD_CTLR_ARE_NS | GICD_CTLR_GRP1NS)) !=
		    (GICD_CTLR_ARE_NS | GICD_CTLR_GRP1NS) || !(sre & 1u) ||
		    !(igrpen1 & 1u) || (pmr & 0xffu) <= RUBY_IRQ_PRIO ||
		    (ctlr & GICD_CTLR_RWP)) {
			printf("RUBY IRQ: native preflight failed ctlr=%08x sre=%x grpen1=%x pmr=%x\n",
			    ctlr, sre, igrpen1, pmr);
			__atomic_store_n(&g_parent_state, 3, __ATOMIC_RELEASE);
			return EINVAL;
		}
		if (ruby_eint_native_enable(1) != 0) {
			printf("RUBY IRQ: native parent enable failed\n");
			__atomic_store_n(&g_parent_state, 3, __ATOMIC_RELEASE);
			return EIO;
		}
		ruby_eint_set_parent_owned(1);
		__atomic_store_n(&g_parent_state, 2, __ATOMIC_RELEASE);
		printf("RUBY IRQ: native parent running intid=%u\n",
		    RUBY_IRQ_INTID);
		return 0;
	}

	smc_rc = ruby_irq_smc_dump(RUBY_IRQ_INTID, &smc);
	if (smc_rc >= 0 && ((smc >> 1) & 1u) == 0) {
		printf("RUBY IRQ: SMC says INTID%u is Group0/secure; refusing\n",
		    RUBY_IRQ_INTID);
		__atomic_store_n(&g_parent_state, 3, __ATOMIC_RELEASE);
		return EPERM;
	}

	ctlr = ruby_rd32(g_gicd, GICD_CTLR);
	sre = (uint32_t)__builtin_arm_rsr64("ICC_SRE_EL1");
	igrpen1 = (uint32_t)__builtin_arm_rsr64("ICC_IGRPEN1_EL1");
	pmr = (uint32_t)__builtin_arm_rsr64("ICC_PMR_EL1");
	cfg = ruby_rd32(g_gicd, GICD_ICFGR_288);
	if ((ctlr & (GICD_CTLR_ARE_NS | GICD_CTLR_GRP1NS)) !=
	    (GICD_CTLR_ARE_NS | GICD_CTLR_GRP1NS) || !(sre & 1u) ||
	    !(igrpen1 & 1u) || (pmr & 0xffu) <= RUBY_IRQ_PRIO ||
	    (cfg & 3u) != 0 || (ctlr & GICD_CTLR_RWP)) {
		printf("RUBY IRQ: preflight failed ctlr=%08x sre=%x grpen1=%x pmr=%x cfg=%x\n",
		    ctlr, sre, igrpen1, pmr, cfg & 3u);
		__atomic_store_n(&g_parent_state, 3, __ATOMIC_RELEASE);
		return EINVAL;
	}

	g_saved_enable9 = ruby_rd32(g_gicd, GICD_ISENABLER9);
	g_saved_prio = ruby_rd32(g_gicd, GICD_IPRIORITY_288);
	g_saved_icfgr = ruby_rd32(g_gicd, GICD_ICFGR_288);
	g_saved_router = ruby_rd64(g_gicd, GICD_IROUTER_288);

	disable_preemption();
	ml_install_interrupt_handler(NULL, RUBY_IRQ_INTID, NULL,
	    ruby_irq_isr, NULL);
	mpidr = __builtin_arm_rsr64("MPIDR_EL1");
	enable_preemption();
	route = ruby_irq_route(mpidr);

	__atomic_store_n(&g_fatal, 0, __ATOMIC_RELEASE);
	__atomic_store_n(&g_parent_isr, 0, __ATOMIC_RELEASE);
	__atomic_store_n(&g_parent_spurious, 0, __ATOMIC_RELEASE);
	__atomic_store_n(&g_parent_nopending, 0, __ATOMIC_RELEASE);

	prio = ruby_rd32(g_gicd, GICD_IPRIORITY_288);
	ruby_wr32(g_gicd, GICD_IPRIORITY_288,
	    (prio & ~0xffu) | RUBY_IRQ_PRIO);
	ruby_wr32(g_gicd, GICD_ICFGR_288, cfg & ~3u);
	ruby_wr64(g_gicd, GICD_IROUTER_288, route);
	ruby_wr32(g_gicd, GICD_ISENABLER9, 1u);

	if (ruby_irq_rwp() != 0 ||
	    (ruby_rd32(g_gicd, GICD_ISENABLER9) & 1u) == 0) {
		en9 = ruby_rd32(g_gicd, GICD_ISENABLER9);
		printf("RUBY IRQ: parent enable failed en9=%08x\n", en9);
		ruby_wr32(g_gicd, GICD_ICENABLER9, 1u);
		(void)ruby_irq_rwp();
		ruby_wr32(g_gicd, GICD_IPRIORITY_288, g_saved_prio);
		ruby_wr32(g_gicd, GICD_ICFGR_288, g_saved_icfgr);
		ruby_wr64(g_gicd, GICD_IROUTER_288, g_saved_router);
		if (g_saved_enable9 & 1u)
			ruby_wr32(g_gicd, GICD_ISENABLER9, 1u);
		(void)ruby_irq_rwp();
		ml_install_interrupt_handler(NULL, RUBY_IRQ_INTID, NULL,
		    NULL, NULL);
		__atomic_store_n(&g_parent_state, 3, __ATOMIC_RELEASE);
		return EIO;
	}

	ruby_eint_set_parent_owned(1);
	__atomic_store_n(&g_parent_state, 2, __ATOMIC_RELEASE);
	printf("RUBY IRQ: parent running intid=%u mpidr=%016llx route=%016llx en9=%08x smc_group=%d\n",
	    RUBY_IRQ_INTID, (unsigned long long)mpidr,
	    (unsigned long long)route, ruby_rd32(g_gicd, GICD_ISENABLER9),
	    smc_rc >= 0 ? (int)((smc >> 1) & 1u) : -1);
	return 0;
}

void
ruby_irq_parent_stop(void)
{
	int expected = 2;

	ruby_irq_init();
	if (!__atomic_compare_exchange_n(&g_parent_state, &expected, 1, false,
	    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
		return;

	if (!g_legacy_parent) {
		if (!ruby_eint_native_ready()) {
			__atomic_store_n(&g_parent_state, 0, __ATOMIC_RELEASE);
			return;
		}
		ruby_eint_all_poll_only();
		(void)ruby_eint_native_enable(0);
		ruby_eint_set_parent_owned(0);
		__atomic_store_n(&g_parent_state, 0, __ATOMIC_RELEASE);
		printf("RUBY IRQ: native parent stopped\n");
		return;
	}

	ruby_eint_all_poll_only();
	ruby_wr32(g_gicd, GICD_ICENABLER9, 1u);
	(void)ruby_irq_rwp();
	ruby_wr32(g_gicd, GICD_IPRIORITY_288, g_saved_prio);
	ruby_wr32(g_gicd, GICD_ICFGR_288, g_saved_icfgr);
	ruby_wr64(g_gicd, GICD_IROUTER_288, g_saved_router);
	if (g_saved_enable9 & 1u)
		ruby_wr32(g_gicd, GICD_ISENABLER9, 1u);
	else
		ruby_wr32(g_gicd, GICD_ICENABLER9, 1u);
	(void)ruby_irq_rwp();
	ml_install_interrupt_handler(NULL, RUBY_IRQ_INTID, NULL, NULL, NULL);
	ruby_eint_set_parent_owned(0);
	__atomic_store_n(&g_parent_state, 0, __ATOMIC_RELEASE);
	printf("RUBY IRQ: parent stopped\n");
}

int
ruby_irq_status(struct ruby_irq_status *out)
{
	uint64_t smc;
	long smc_rc;

	if (!out)
		return EINVAL;
	memset(out, 0, sizeof(*out));
	ruby_irq_init();
	if (__atomic_load_n(&g_irq_state, __ATOMIC_ACQUIRE) != 2 || !g_gicd)
		return ENODEV;

	out->gicd_ctlr = ruby_rd32(g_gicd, GICD_CTLR);
	out->gicd_typer = ruby_rd32(g_gicd, GICD_TYPER);
	out->gicd_iidr = ruby_rd32(g_gicd, GICD_IIDR);
	out->group9 = ruby_rd32(g_gicd, GICD_IGROUPR9);
	out->enable9 = ruby_rd32(g_gicd, GICD_ISENABLER9);
	out->pending9 = ruby_rd32(g_gicd, GICD_ISPENDR9);
	out->active9 = ruby_rd32(g_gicd, GICD_ISACTIVER9);
	out->priority288 = ruby_rd32(g_gicd, GICD_IPRIORITY_288);
	out->icfgr = ruby_rd32(g_gicd, GICD_ICFGR_288);
	out->router288 = ruby_rd64(g_gicd, GICD_IROUTER_288);
	smc_rc = ruby_irq_smc_dump(RUBY_IRQ_INTID, &smc);
	if (smc_rc >= 0) {
		out->smc_valid = 1;
		out->smc_raw = smc;
		out->smc_enable = (uint32_t)(smc & 1u);
		out->smc_group = (uint32_t)((smc >> 1) & 1u);
		out->smc_prio = (uint32_t)((smc >> 2) & 0xffu);
		out->smc_sens = (uint32_t)((smc >> 10) & 1u);
		out->smc_pending = (uint32_t)((smc >> 11) & 1u);
		out->smc_active = (uint32_t)((smc >> 12) & 1u);
		/* GIC-600 shifts the target mask one bit further. */
		if (((out->gicd_iidr >> 24) & 0xffu) == 0x2u)
			out->smc_target = (uint32_t)((smc >> 15) & 0xffffu);
		else
			out->smc_target = (uint32_t)((smc >> 14) & 0xffffu);
	}
	out->mpidr = __builtin_arm_rsr64("MPIDR_EL1");
	out->icc_sre = __builtin_arm_rsr64("ICC_SRE_EL1");
	if (out->icc_sre & 1u) {
		out->icc_ctlr = __builtin_arm_rsr64("ICC_CTLR_EL1");
		out->icc_pmr = __builtin_arm_rsr64("ICC_PMR_EL1");
		out->icc_bpr1 = __builtin_arm_rsr64("ICC_BPR1_EL1");
		out->icc_igrpen1 = __builtin_arm_rsr64("ICC_IGRPEN1_EL1");
		out->icc_hppir1 = __builtin_arm_rsr64("ICC_HPPIR1_EL1");
	}
	out->armed = ruby_irq_parent_running();
	out->fatal = __atomic_load_n(&g_fatal, __ATOMIC_ACQUIRE);
	out->isr_count = __atomic_load_n(&g_parent_isr, __ATOMIC_ACQUIRE);
	out->spurious_count = __atomic_load_n(&g_parent_spurious,
	    __ATOMIC_ACQUIRE);
	out->event_count = 0;	/* demux counters live in eint status */
	return 0;
}

int
ruby_irq_arm(void)
{
	int rc = ruby_irq_parent_start();

	printf("RUBY IRQ: arm rc=%d\n", rc);
	return rc;
}

void
ruby_irq_disarm(void)
{
	ruby_irq_parent_stop();
}

void
ruby_irq_isr(void *target, void *refCon, void *nub, int source)
{
	int handled;

	(void)target;
	(void)refCon;
	(void)nub;

	if (source != (int)RUBY_IRQ_INTID) {
		__atomic_add_fetch(&g_parent_spurious, 1, __ATOMIC_RELAXED);
		return;
	}

	handled = ruby_eint_demux_isr();
	if (handled > 0) {
		__atomic_add_fetch(&g_parent_isr, handled, __ATOMIC_RELAXED);
		__atomic_store_n(&g_parent_nopending, 0, __ATOMIC_RELEASE);
		return;
	}

	/*
	 * Parent asserted with no EINT line pending.  Keep the parent for
	 * the other children; only a sustained run of such entries fuses
	 * it and leaves every child polling.
	 */
	__atomic_add_fetch(&g_parent_spurious, 1, __ATOMIC_RELAXED);
	if (__atomic_add_fetch(&g_parent_nopending, 1, __ATOMIC_RELAXED) < 16)
		return;

	__atomic_store_n(&g_fatal, 1, __ATOMIC_RELEASE);
	ruby_wr32(g_gicd, GICD_ICENABLER9, 1u);
	ruby_eint_all_poll_only();
}

#endif /* ARM64_BOARD_CONFIG_SWEET */
