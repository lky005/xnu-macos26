#ifndef RUBY_BATTERY_H
#define RUBY_BATTERY_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct ruby_battery_sample {
	uint16_t ocv_code;
	uint8_t chg_stat;
	uint8_t fod_stat;
	uint8_t usb_status;
};

int ruby_battery_init(void);
int ruby_battery_read(struct ruby_battery_sample *sample);
int ruby_battery_last_external(void);
uint32_t ruby_battery_poll_seq(void);
void ruby_battery_lock(void);
void ruby_battery_unlock(void);
void ruby_battery_taken(int taken);
int ruby_i2c5_lock_init(void);
int ruby_i2c5_acquire(void);
void ruby_i2c5_release(void);

#ifdef __cplusplus
}
#endif

#endif /* RUBY_BATTERY_H */
