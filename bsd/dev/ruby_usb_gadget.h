#ifndef _RUBY_USB_GADGET_H_
#define _RUBY_USB_GADGET_H_

#include <mach/vm_types.h>
#include <sys/types.h>

/*
 * 0329a6: L4-L6 gadget.  EP0 FIFO/state machine, descriptors, function
 * registry, standard requests and the vendor 0x21-0x2E handlers move
 * here verbatim from ruby_usb.c.
 */
uint32_t ruby_build_cfg_desc(uint8_t *out);
void ruby_ep0_set_maxpacket(vm_offset_t mac);
void ruby_ep0_write_fifo(vm_offset_t mac, const uint8_t *src, uint32_t len);
void ruby_ep0_read_fifo_bytes(vm_offset_t mac, uint8_t *dst, uint32_t len);
void ruby_ep0_drain_fifo(vm_offset_t mac, uint32_t len);
int ruby_ep0_tx_step(vm_offset_t mac, uint32_t t, int strict);
void ruby_ep0_tx_pump(vm_offset_t mac, uint32_t t);
void ruby_ep0_ack(vm_offset_t mac, uint32_t t, uint16_t key, uint32_t wlen);
void ruby_ep0_stall(vm_offset_t mac, uint32_t t, uint16_t key, uint32_t wlen);
void ruby_ep0_send(vm_offset_t mac, uint32_t t, uint16_t key, const uint8_t *data, uint32_t len, uint32_t wlen);
void ruby_ep0_tx_service(vm_offset_t mac, uint32_t t);
const uint8_t * ruby_descriptor(uint32_t value, uint32_t *len);
void ruby_config_eps(vm_offset_t mac);
void ruby_ep0_standard(vm_offset_t mac, uint32_t t, uint8_t type, uint8_t req, uint32_t value, uint32_t index, uint32_t wlen);
void ruby_ep0_capture(vm_offset_t mac, uint32_t t);
void ruby_ep0_service(vm_offset_t mac, uint32_t t);
void ruby_usb_frame_watchdog(vm_offset_t mac);
void ruby_ep0_thread(void *arg, wait_result_t wr);
void ruby_ep0_vendor_state(vm_offset_t mac, uint32_t t, uint32_t wlen);
void ruby_ep0_vendor_txprobe(vm_offset_t mac, uint32_t t, uint32_t wlen);
void ruby_ep0_vendor_audit(vm_offset_t mac, uint32_t t, uint32_t wlen);
void ruby_ep0_vendor_diag(vm_offset_t mac, uint32_t t, uint32_t wlen);
void ruby_ep0_vendor_rx(vm_offset_t mac, uint32_t t, uint32_t wlen);
void ruby_ep0_vendor_rx_gpd(vm_offset_t mac, uint32_t t, uint32_t wlen);
void ruby_ep0_vendor_rx_reset(vm_offset_t mac, uint32_t t, uint32_t wlen);
void ruby_ep0_vendor_ep0_diag(vm_offset_t mac, uint32_t t, uint32_t wlen);
void ruby_ep0_vendor_ep0_bulk(vm_offset_t mac, uint32_t t, uint32_t wlen);
void ruby_ep0_vendor_log_info(vm_offset_t mac, uint32_t t, uint32_t wlen);
void ruby_ep0_vendor_probe_read(vm_offset_t mac, uint32_t t, uint32_t value, uint32_t index, uint32_t wlen);
void ruby_ep0_vendor_probe_write(vm_offset_t mac, uint32_t t, uint32_t value, uint32_t index, uint32_t wlen);
void ruby_ep0_vendor_cmd(vm_offset_t mac, uint32_t t, uint32_t value, uint32_t index, uint32_t wlen);
void ruby_ep0_vendor_log(vm_offset_t mac, uint32_t t, uint32_t value, uint32_t index, uint32_t wlen);
void ruby_ep0_quiet_reset(vm_offset_t mac);

extern int ruby_acm_cmd;
extern int ruby_cfg_pre;
extern int ruby_cfgrst_mode;
extern int ruby_clr01_en;
extern int ruby_enum_profile;
extern int ruby_irq_mode;
extern int ruby_recover_mask;
extern uint16_t ruby_acm_control_state;
extern uint32_t ruby_acm_control_state_set;
extern uint32_t ruby_acm_line_coding_set;
extern uint32_t ruby_bulk_dup_a;
extern uint32_t ruby_bulk_dup_b;
extern uint32_t ruby_bulk_dup_cnt;
extern uint32_t ruby_cfg_buf_len;
extern uint32_t ruby_clr81_hits[4];
extern uint32_t ruby_clr81_reqs;
extern uint32_t ruby_cmd_busy;
extern uint32_t ruby_cmd_busy_rejects;
extern uint32_t ruby_cmd_done;
extern uint32_t ruby_cmd_out_len;
extern uint32_t ruby_cmd_out_pending;
extern uint32_t ruby_cmd_out_seq;
extern uint32_t ruby_ep2log_on;
extern uint32_t ruby_err_last;
extern uint32_t ruby_probe_enabled;
extern uint32_t ruby_probe_wr_pa;
extern uint32_t ruby_push_seq;
extern uint32_t ruby_push_tries;
extern uint32_t ruby_q1_last;
extern uint32_t ruby_recover_suppressed[3];
extern uint32_t ruby_rx_ring_n;
extern uint32_t ruby_stall_seen;
extern uint32_t ruby_tx_ring_n;
extern uint32_t ruby_txkick_starts;
extern uint8_t ruby_acm_line_coding[7];
extern uint8_t ruby_cfg_buf[RUBY_DESC_MAX];
extern uint8_t ruby_config;
extern uint8_t ruby_dev_desc[18];
extern uint8_t ruby_str_ser[10];
extern vm_offset_t ruby_ippc_base;
extern vm_offset_t ruby_mac_base;
extern vm_offset_t ruby_phy_base;
extern volatile uint32_t ruby_enum_assist_until;
extern volatile uint32_t ruby_probe_wr_pending;
int ruby_probe_read32(uint32_t pa, uint32_t *out);
int ruby_probe_write32(uint32_t pa, uint32_t val);
vm_offset_t ruby_probe_lookup(uint32_t pa, uint32_t len, const char **name);
void ruby_ep2_config(vm_offset_t mac);
void ruby_trace(uint32_t t, uint16_t type, uint16_t a, uint32_t b, uint32_t c,
    uint32_t d);

extern const uint8_t ruby_str_lang[4];
extern const uint8_t ruby_str_mfg[10];
extern const uint8_t ruby_str_prod[24];
extern const uint8_t ruby_str_msft[18];
extern char ruby_cmd_line[];
extern uint32_t sweet_log_copy(uint64_t *pos, char *out, uint32_t max);
extern uint64_t sweet_log_position(void);

#endif /* _RUBY_USB_GADGET_H_ */
