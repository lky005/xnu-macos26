#ifndef _RUBY_ECM_H_
#define _RUBY_ECM_H_

#include <sys/types.h>

/* ruby CDC-ECM (ruby_enum=3), bsd/dev/ruby_ecm.c */
void ruby_ecm_start(void);
int ruby_ecm_enabled(void);
int ruby_ecm_tx_pending(void);
uint32_t ruby_ecm_tx_dequeue(uint8_t *buf, uint32_t max);
void ruby_ecm_rx(const uint8_t *data, uint32_t len);
void ruby_ecm_status(void);
int ruby_ecm_queue_frame(const uint8_t *data, uint32_t len);
void ruby_ecm_link_arm(void);
int ruby_ecm_link_step_pending(void);
void ruby_ecm_config_en0(void);
void ruby_ecm_ioeth_en0up(void);
#include <mach/vm_types.h>
void ruby_ecm_link_poll(vm_offset_t mac);

#endif /* _RUBY_ECM_H_ */
