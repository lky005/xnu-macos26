#ifndef RUBY_IRQ_H
#define RUBY_IRQ_H

#include <stdint.h>

/* GIC_SPI 256 -> INTID 288 (SPI numbers are INTIDs minus 32). */
#define RUBY_IRQ_INTID 288u

struct ruby_irq_status {
	uint32_t gicd_ctlr;
	uint32_t gicd_typer;
	uint32_t gicd_iidr;
	uint32_t group9;
	uint32_t enable9;
	uint32_t pending9;
	uint32_t active9;
	uint32_t priority288;
	uint32_t icfgr;
	uint64_t router288;
	uint64_t mpidr;
	uint64_t icc_sre;
	uint64_t icc_ctlr;
	uint64_t icc_pmr;
	uint64_t icc_bpr1;
	uint64_t icc_igrpen1;
	uint64_t icc_hppir1;
	uint64_t smc_raw;
	uint32_t smc_valid;
	uint32_t smc_enable;
	uint32_t smc_group;
	uint32_t smc_prio;
	uint32_t smc_sens;
	uint32_t smc_pending;
	uint32_t smc_active;
	uint32_t smc_target;
	uint32_t armed;
	uint32_t fatal;
	uint32_t isr_count;
	uint32_t spurious_count;
	uint32_t event_count;
};

int ruby_irq_status(struct ruby_irq_status *out);
int ruby_irq_parent_start(void);
void ruby_irq_parent_stop(void);
int ruby_irq_parent_running(void);
int ruby_irq_arm(void);
void ruby_irq_disarm(void);
void ruby_irq_isr(void *target, void *refCon, void *nub, int source);

#endif /* RUBY_IRQ_H */
