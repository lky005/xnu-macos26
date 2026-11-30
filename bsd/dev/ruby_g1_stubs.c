/*
 * ruby G1: minimal stubs for probe/battery glue not yet ported.
 * The USB/ECM path only needs VBUS-external state and a poll sequence.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <pexpert/pexpert.h>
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

/*
 * Ported from the iOS16 line (patches/0152-ruby-reboot.patch): the LK
 * bootloader reads TOPRGU+0x24 (NONRST2, low four bits) after a reset;
 * 3 is BOOT_BOOTLOADER.  The SWRST needs the LK sequence (restart key,
 * then KEY|EXTEN|AUTO, then the SWRST key) or the CPU just hangs.
 */
#define RUBY_TOPRGU_PA     0x10007000u
#define RUBY_TOPRGU_SIZE   0x1000u
#define RUBY_WDT_MODE      0x00u
#define RUBY_WDT_RST       0x08u
#define RUBY_WDT_SWRST     0x14u
#define RUBY_WDT_NONRST2   0x24u
#define RUBY_WDT_MODE_KEY  0x22000000u
#define RUBY_WDT_MODE_EXTEN (1u << 2)
#define RUBY_WDT_MODE_AUTO  (1u << 4)
#define RUBY_WDT_SWRST_KEY 0x1209u
#define RUBY_BOOT_BOOTLOADER 3u

static vm_offset_t ruby_wdt_base;
static int ruby_reboot_allowed = -1;

static uint32_t
ruby_wdt_rd32(uint32_t off)
{
	return *(volatile uint32_t *)(ruby_wdt_base + off);
}

static void
ruby_wdt_wr32(uint32_t off, uint32_t val)
{
	__asm__ volatile("dmb oshst" ::: "memory");
	*(volatile uint32_t *)(ruby_wdt_base + off) = val;
	__asm__ volatile("dsb osh" ::: "memory");
}

int
ruby_probe_cmd(char *line)
{
	uint32_t old, new, mode;

	if (line == NULL) {
		return 0;
	}
	if (strncmp(line, "reboot", 6) != 0) {
		return 0;
	}
	if (strcmp(line, "reboot bootloader") != 0) {
		printf("RUBY CMD: err: reboot bootloader\n");
		return 1;
	}

	if (ruby_reboot_allowed < 0) {
		int v = 0;
		ruby_reboot_allowed = PE_parse_boot_argn("rubyreboot", &v, sizeof(v)) && v == 1;
	}
	if (!ruby_reboot_allowed) {
		printf("RUBY WDT: reboot locked (rubyreboot=1)\n");
		return 1;
	}
	if (ruby_wdt_base == 0) {
		extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
		ruby_wdt_base = ml_io_map(RUBY_TOPRGU_PA, RUBY_TOPRGU_SIZE);
	}
	if (ruby_wdt_base == 0) {
		printf("RUBY WDT: not mapped\n");
		return 1;
	}

	old = ruby_wdt_rd32(RUBY_WDT_NONRST2);
	new = (old & ~0xfu) | RUBY_BOOT_BOOTLOADER;
	ruby_wdt_wr32(RUBY_WDT_NONRST2, new);
	printf("RUBY WDT: boot mode old=%08x new=%08x read=%08x\n",
	    old, new, ruby_wdt_rd32(RUBY_WDT_NONRST2));
	ruby_wdt_wr32(RUBY_WDT_RST, 0x1971u);
	mode = RUBY_WDT_MODE_KEY | RUBY_WDT_MODE_EXTEN | RUBY_WDT_MODE_AUTO;
	ruby_wdt_wr32(RUBY_WDT_MODE, mode);
	printf("RUBY WDT: swrst mode=%08x key=%04x\n", mode, RUBY_WDT_SWRST_KEY);
	ruby_wdt_wr32(RUBY_WDT_SWRST, RUBY_WDT_SWRST_KEY);
	return 1;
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