/*
 * ruby: kernel console ring used by the USB EP2 live-log channel.
 * Implements the upstream sweet_log_* interface consumed by ruby_usb.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <kern/locks.h>
#include <os/atomic_private.h>

#define SWEET_LOG_SIZE (4u << 20)

static char sweet_log_ring[SWEET_LOG_SIZE];
static uint64_t _Atomic sweet_log_total;

void
sweet_log_append(const char *c, int size)
{
	uint64_t at;

	if (size <= 0) {
		return;
	}
	at = os_atomic_add_orig(&sweet_log_total, (uint64_t)size, relaxed);
	for (int i = 0; i < size; i++) {
		sweet_log_ring[(at + (uint64_t)i) % SWEET_LOG_SIZE] = c[i];
	}
}

uint32_t
sweet_log_copy(uint64_t *pos, char *out, uint32_t max)
{
	uint64_t total = os_atomic_load(&sweet_log_total, relaxed);
	uint32_t n;

	if (total - *pos > SWEET_LOG_SIZE) {
		*pos = total - SWEET_LOG_SIZE;
	}
	n = (uint32_t)MIN((uint64_t)max, total - *pos);
	for (uint32_t i = 0; i < n; i++) {
		out[i] = sweet_log_ring[(*pos + i) % SWEET_LOG_SIZE];
	}
	*pos += n;
	return n;
}

uint64_t
sweet_log_position(void)
{
	return os_atomic_load(&sweet_log_total, relaxed);
}