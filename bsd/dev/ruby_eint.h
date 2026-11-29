#ifndef RUBY_EINT_H
#define RUBY_EINT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum ruby_eint_trigger {
	RUBY_EINT_EDGE_FALLING = 0,
	RUBY_EINT_EDGE_RISING,
	RUBY_EINT_LEVEL_LOW,
	RUBY_EINT_LEVEL_HIGH,
};

struct ruby_eint;

struct ruby_eint_port {
	uint32_t sta;
	uint32_t mask;
	uint32_t sens;
	uint32_t pol;
};

enum ruby_eint_state {
	RUBY_EINT_FREE = 0,
	RUBY_EINT_RESERVED,   /* registered, gated, init pending */
	RUBY_EINT_ACTIVE,     /* DOM on, line unmasked */
	RUBY_EINT_DEFERRED,   /* ISR gated the line and woke the owner */
	RUBY_EINT_STUCK,      /* service failed; keep DOM off, poll */
	RUBY_EINT_POLL_ONLY,  /* IRQ fused for this line; poll only */
};

struct ruby_eint_child {
	const char *name;
	int (*init)(void *cookie);
	int (*service)(void *cookie);
	void (*fault)(void *cookie, uint32_t reason);
	void *cookie;
};

/* IOInterruptController child spec: first word is the vector number. */
struct ruby_eint_spec {
	uint32_t line;
	uint32_t flags;
};

#define RUBY_EINT_EDGE  0u
#define RUBY_EINT_LEVEL 1u

/* Chained-demux child API (0165).  The owner thread drives the state
 * machine: attach -> (device init/clear) -> activate -> wait ->
 * service_done.  Core never calls the child from interrupt context. */
struct ruby_eint *ruby_eint_attach(uint32_t line,
    enum ruby_eint_trigger trig, const struct ruby_eint_child *child);
int ruby_eint_activate(struct ruby_eint *e);
void ruby_eint_deactivate(struct ruby_eint *e);
void ruby_eint_detach(struct ruby_eint *e);
int ruby_eint_wait(struct ruby_eint *e, unsigned ms);
int ruby_eint_service_done(struct ruby_eint *e, int ok, int source_clear);
int ruby_eint_active(struct ruby_eint *e);
int ruby_eint_deferred(struct ruby_eint *e);
int ruby_eint_poll_only(struct ruby_eint *e);
void ruby_eint_force_poll(struct ruby_eint *e);
int ruby_eint_demux_isr(void);
void ruby_eint_all_poll_only(void);
const char *ruby_eint_state_name(uint32_t state);

void ruby_eint_init(void);
struct ruby_eint *ruby_eint_acquire(uint32_t line,
    enum ruby_eint_trigger trig);
void ruby_eint_release(struct ruby_eint *e);
int ruby_eint_pending(struct ruby_eint *e);
void ruby_eint_ack(struct ruby_eint *e);
void ruby_eint_mask(uint32_t line);
void ruby_eint_unmask(uint32_t line);
int ruby_eint_line_used(uint32_t line);
int ruby_eint_isr_handle(uint32_t line);
void ruby_eint_set_parent_owned(int owned);
typedef void (*ruby_eint_raise_fn)(uint32_t line, void *ctx);
void ruby_eint_set_raise_handler(ruby_eint_raise_fn fn, void *ctx);
int ruby_eint_b1_mode(void);
int ruby_eint_safe(void);
int ruby_eint_read_port(uint32_t port, struct ruby_eint_port *out);
uint32_t ruby_eint_dom_read(uint32_t port);
void ruby_eint_dom_set(uint32_t line, int enable);
void ruby_eint_status(void);
int ruby_eint_selftest(uint32_t line, uint32_t ms);

#ifdef __cplusplus
}
#endif

#endif /* RUBY_EINT_H */
