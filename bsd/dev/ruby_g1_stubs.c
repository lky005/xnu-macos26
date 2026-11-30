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

/* --- G1 link stubs: subsystem not ported yet (2026-11-30) --- */

#include <sys/proc.h>
#include <sys/sysproto.h>
#include <sys/errno.h>
#include <pexpert/pexpert.h>
#include "ruby_usb_io.h"

/* Scion sweet_* trace hooks (APSL-2.0), same semantics as
 * bsd/dev/arm/systemcalls.c: boot-arg driven, both off by default. */
int
sweet_trace_left(void)
{
	static int left = -1;

	if (left < 0) {
		int n = 0;

		PE_parse_boot_argn("sweettrace", &n, sizeof(n));
		left = n;
	}
	return left > 0 ? left-- : 0;
}

bool
sweet_trace_match(const char *comm, int pid)
{
	static char name[MAXCOMLEN + 1];
	static int state = -1;

	if (state < 0) {
		state = PE_parse_boot_argn("sweettracename", name, sizeof(name)) ? 1 : 0;
	}
	if (state == 0) {
		return pid == 1;
	}
	return strncmp(comm, name, MAXCOMLEN) == 0;
}

/* UFS is not ported in G1; ufsroot0 must fail cleanly (IOKitBSDInit panics). */
int
sweet_ufs_rootdev(dev_t *dev)
{
	(void)dev;
	return ENODEV;
}

/* USB tty/raw console companions are deferred; EP2 live-log still works. */
int
ruby_tty_init(void)
{
	return 0;
}

int
ruby_raw_init(void)
{
	return 0;
}

void
ruby_tty_input(const uint8_t *data, uint32_t len)
{
	(void)data;
	(void)len;
}

void
ruby_tty_detach(void)
{
}

void
ruby_raw_input(const uint8_t *data, uint32_t len)
{
	(void)data;
	(void)len;
}

void
ruby_raw_detach(void)
{
}

uint32_t
ruby_raw_space(void)
{
	return 0;
}

/* Ruby EINT native bridge is not ported; the GIC-only path is used. */
int
ruby_eint_native_ready(void)
{
	return 0;
}

int
ruby_eint_native_fused(void)
{
	return 0;
}

int
ruby_eint_native_enable(int on)
{
	(void)on;
	return -1;
}

/* Darwin 27 interface syscalls added by the Scion baseline; the macOS 26.5
 * userspace does not use them. ENOTSUP until G1.2 ports the implementations. */
int
fchflagsat(proc_t p, struct fchflagsat_args *uap, int32_t *retval)
{
	(void)p;
	(void)uap;
	(void)retval;
	return ENOTSUP;
}

int
fsctlat(proc_t p, struct fsctlat_args *uap, int32_t *retval)
{
	(void)p;
	(void)uap;
	(void)retval;
	return ENOTSUP;
}

int
getumask(proc_t p, struct getumask_args *uap, int32_t *retval)
{
	(void)p;
	(void)uap;
	(void)retval;
	return ENOTSUP;
}

int
guarded_ftruncate_np(proc_t p, struct guarded_ftruncate_np_args *uap, int32_t *retval)
{
	(void)p;
	(void)uap;
	(void)retval;
	return ENOTSUP;
}

/* libfirehose_kernel.a ships x86_64/arm64e only; a plain arm64 kernel gets
 * no-op stubs (Scion unit-test signatures). Firehose streaming stays off. */
typedef void *firehose_buffer_t;
typedef void *firehose_tracepoint_t;
typedef int firehose_stream_t;
typedef uint64_t firehose_tracepoint_id_u;
typedef struct {
	uint64_t opaque[2];
} firehose_push_reply_t;

firehose_buffer_t
__firehose_buffer_create(size_t *size)
{
	if (size != NULL) {
		*size = 0;
	}
	return NULL;
}

int
__firehose_kernel_configuration_valid(uint8_t chunk_count, uint8_t io_pages)
{
	(void)chunk_count;
	(void)io_pages;
	return 0;
}

firehose_tracepoint_t
__firehose_buffer_tracepoint_reserve(uint64_t stamp, firehose_stream_t stream,
    uint16_t pubsize, uint16_t privsize, uint8_t **privptr)
{
	(void)stamp;
	(void)stream;
	(void)pubsize;
	(void)privsize;
	(void)privptr;
	return NULL;
}

void
__firehose_buffer_tracepoint_flush(firehose_tracepoint_t vat,
    firehose_tracepoint_id_u vatid)
{
	(void)vat;
	(void)vatid;
}

bool
__firehose_merge_updates(firehose_push_reply_t update)
{
	(void)update;
	return false;
}