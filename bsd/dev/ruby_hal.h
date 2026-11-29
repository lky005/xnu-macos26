#ifndef RUBY_HAL_H
#define RUBY_HAL_H

#include <stdint.h>

#define RUBY_I2C_BUDGET 4000u

struct ruby_i2c_bus {
	uint8_t bus;
	uintptr_t gpio, cfg;
	uint32_t dir_off, do_off, di_off;
	uint32_t mode_off, mode_scl_shift, mode_sda_shift;
	uint32_t ies_off, ies_scl_shift, ies_sda_shift;
	uint32_t pu_off, pu_scl_shift, pu_sda_shift;
	uint32_t pd_off, pd_scl_shift, pd_sda_shift;
	uint32_t smt_off, smt_scl_shift, smt_sda_shift;
	uint32_t drv_scl_off, drv_scl_shift;
	uint32_t drv_sda_off, drv_sda_shift;
	uint32_t taken;
	uint32_t s_mode_scl, s_mode_sda;
	uint32_t s_dir_scl, s_dir_sda;
	uint32_t s_do_scl, s_do_sda;
	uint32_t s_ies_scl, s_ies_sda;
	uint32_t s_pu_scl, s_pu_sda;
	uint32_t s_pd_scl, s_pd_sda;
	uint32_t s_smt_scl, s_smt_sda;
	uint32_t s_drv_scl, s_drv_sda;
	uint32_t budget;
	const char *tag;
};

void ruby_i2c_bus_init(struct ruby_i2c_bus *b, uint8_t bus, uintptr_t gpio,
    uintptr_t cfg, const char *tag);
int ruby_i2c_take(struct ruby_i2c_bus *b);
void ruby_i2c_release(struct ruby_i2c_bus *b);
int ruby_i2c_start(struct ruby_i2c_bus *b);
void ruby_i2c_stop(struct ruby_i2c_bus *b);
int ruby_i2c_write_byte(struct ruby_i2c_bus *b, uint8_t val);
int ruby_i2c_read_byte(struct ruby_i2c_bus *b, int ack);
int ruby_i2c_read_regs(struct ruby_i2c_bus *b, uint8_t addr, uint8_t reg,
    uint8_t *buf, uint32_t len);
void ruby_i2c_recover(struct ruby_i2c_bus *b);

uint32_t ruby_rd32(uintptr_t base, uint32_t off);
void ruby_wr32(uintptr_t base, uint32_t off, uint32_t val);
uint16_t ruby_rd16(uintptr_t base, uint32_t off);
uint32_t ruby_mask(uint32_t width);
uint32_t ruby_field_get(uintptr_t base, uint32_t off, uint32_t shift,
    uint32_t width);
void ruby_field_set(uintptr_t base, uint32_t off, uint32_t shift,
    uint32_t width, uint32_t val);
int ruby_pwrap_read(uintptr_t pwrap, uint16_t reg, uint16_t *val);

#endif /* RUBY_HAL_H */
