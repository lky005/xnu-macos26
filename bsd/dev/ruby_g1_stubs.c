/*
 * ruby G1: minimal stubs for probe/battery glue not yet ported.
 * The USB/ECM path only needs VBUS-external state and a poll sequence.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include "ruby_battery.h"
#include "ruby_probe.h"

int
ruby_battery_init(void)
{
	return 0;
}

int
ruby_battery_read(struct ruby_battery_sample *sample)
{
	if (sample != NULL) {
		memset(sample, 0, sizeof(*sample));
	}
	return -1;
}

int
ruby_battery_last_external(void)
{
	/* Host-powered G1 bring-up; replace with PMIC/charger once ported. */
	return 1;
}

uint32_t
ruby_battery_poll_seq(void)
{
	return 0;
}

void
ruby_battery_lock(void)
{
}

void
ruby_battery_unlock(void)
{
}

void
ruby_battery_taken(int taken)
{
	(void)taken;
}

int
ruby_i2c5_lock_init(void)
{
	return 0;
}

int
ruby_i2c5_acquire(void)
{
	return 0;
}

void
ruby_i2c5_release(void)
{
}

int
ruby_probe_init(void)
{
	return 0;
}

int
ruby_probe_cmd(char *line)
{
	(void)line;
	return 0;
}