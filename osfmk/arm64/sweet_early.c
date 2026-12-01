/*
 * Redmi Note 10 Pro bootstrap console. No allocation, locks, ADT parsing or
 * per-CPU state: panic() can reach this before a current thread exists.
 * start.s maps the splash framebuffer VA=PA as Normal Non-Cacheable memory.
 * arm_vm_init installs a reserved kernel VA alias before removing TTBR0;
 * retain this console until the normal framebuffer serial console is ready.
 */
#include <arm64/sweet_early.h>

#if defined(SWEET) && defined(A5XELTE)
#include <stdint.h>
#include <kern/misc_protos.h>

/* The bootstrap TTBR0 maps DECON scanout VA=PA until arm_vm_init. */
#define A5_FB ((volatile uint32_t *)(uintptr_t)A5XELTE_CONSOLE_PA)
#define A5_STRIDE (A5XELTE_FB_STRIDE / 4u)
#define A5_SCALE ((unsigned int)A5XELTE_FB_TEXT_SCALE)
#define A5_ROW_HEIGHT (16u * A5_SCALE)
#define A5_COL_WIDTH (8u * A5_SCALE)
#define A5_COLS (A5XELTE_FB_WIDTH / A5_COL_WIDTH)
extern unsigned char iso_font[256 * 16];
static unsigned int a5_row = 4, a5_col, a5_active = 1, a5_panicking;

static void
a5_clear_row(void)
{
	for (unsigned int y = 0; y < A5_ROW_HEIGHT; y++) {
		volatile uint32_t *line = A5_FB + (a5_row * A5_ROW_HEIGHT + y) * A5_STRIDE;
		for (unsigned int x = 0; x < A5_STRIDE; x++) {
			line[x] = 0xff000000u;
		}
	}
}

void
sweet_early_putc(char c)
{
	if (!a5_active) {
		return;
	}
	if (c == '\r') {
		a5_col = 0;
		return;
	}
	if (c == '\n' || a5_col >= A5_COLS) {
		a5_col = 0;
		a5_row = (a5_row + 1) % ((A5XELTE_CONSOLE_HEIGHT - A5XELTE_CONSOLE_TOP) / A5_ROW_HEIGHT);
		a5_clear_row();
		if (c == '\n') {
			return;
		}
	}
	const unsigned char *glyph = iso_font + (unsigned char)c * 16;
	for (unsigned int gy = 0; gy < 16; gy++) {
		for (unsigned int sy = 0; sy < A5_SCALE; sy++) {
			volatile uint32_t *line = A5_FB +
			    (a5_row * A5_ROW_HEIGHT + gy * A5_SCALE + sy) * A5_STRIDE +
			    a5_col * A5_COL_WIDTH;
			for (unsigned int gx = 0; gx < 8; gx++) {
				uint32_t pixel = (glyph[gy] & (1u << gx)) ? 0xffffffffu : 0xff000000u;
				for (unsigned int sx = 0; sx < A5_SCALE; sx++) {
					line[gx * A5_SCALE + sx] = pixel;
				}
			}
		}
	}
	a5_col++;
}

static void
a5_string(const char *s)
{
	while (*s) {
		sweet_early_putc(*s++);
	}
}

void
sweet_early_mark(unsigned int stage, const char *label)
{
	if (!a5_active) {
		return;
	}
	a5_string("A5 XNU STAGE ");
	if (stage >= 10) {
		sweet_early_putc((char)('0' + stage / 10 % 10));
	}
	sweet_early_putc((char)('0' + stage % 10));
	a5_string(": ");
	a5_string(label);
	sweet_early_putc('\n');
	__asm__ volatile("dsb sy" ::: "memory");
	/*
	 * 12377 port: stay on through arm_vm_init (the bootstrap TTBR0 still maps
	 * the scanout VA=PA); arm_vm_init calls sweet_early_disable() right
	 * before it drops TTBR0.
	 */
}

void
sweet_early_panic(const char *fmt, va_list *args)
{
	if (!a5_active || a5_panicking) {
		return;
	}
	a5_panicking = 1;
	a5_string("A5 XNU PANIC: ");
	va_list copy;
	va_copy(copy, *args);
	_doprnt(fmt, &copy, sweet_early_putc, 16);
	va_end(copy);
	sweet_early_putc('\n');
	__asm__ volatile("dsb sy" ::: "memory");
}

void sweet_early_relocate(uint64_t base) { (void)base; }
void sweet_early_disable(void) { a5_active = 0; }
#elif defined(SWEET)
#include <stdint.h>
#include <kern/misc_protos.h>

static volatile uint32_t *early_fb = (volatile uint32_t *)(uintptr_t)0x7cdfc000;
#define EARLY_FB early_fb
#define EARLY_WIDTH 1080u
#define EARLY_HEIGHT 2400u
#define EARLY_STRIDE (4352u / 4)
#define EARLY_SCALE 2u
#define EARLY_CELL_W (8u * EARLY_SCALE)
#define EARLY_CELL_H (16u * EARLY_SCALE)
#define EARLY_ROWS ((EARLY_HEIGHT - 32u) / EARLY_CELL_H)
#define EARLY_COLS (EARLY_WIDTH / EARLY_CELL_W)

extern unsigned char iso_font[256 * 16];

/* Initialized data must remain writable until disable, including panics. */
static unsigned int early_row, early_col;
static unsigned int early_started, early_disabled, early_panicking;
static unsigned int early_console_attached;

static void
sweet_early_clear_row(void)
{
	for (unsigned int y = 0; y < EARLY_CELL_H; y++) {
		volatile uint32_t *line = EARLY_FB + (early_row * EARLY_CELL_H + y) * EARLY_STRIDE;
		for (unsigned int x = 0; x < EARLY_STRIDE; x++) {
			line[x] = 0xff000000u;
		}
	}
}

void
sweet_early_putc(char c)
{
	if (early_disabled) {
		return;
	}
	if (!early_started) {
		early_started = 1;
		sweet_early_clear_row();
	}
	if (c == '\r') {
		early_col = 0;
		return;
	}
	if (c == '\n' || early_col == EARLY_COLS) {
		early_col = 0;
		early_row = (early_row + 1) % EARLY_ROWS;
		sweet_early_clear_row();
		if (c == '\n') {
			return;
		}
	}
	const unsigned char *glyph = iso_font + (unsigned char)c * 16;
	for (unsigned int gy = 0; gy < 16; gy++) {
		for (unsigned int sy = 0; sy < EARLY_SCALE; sy++) {
			volatile uint32_t *line = EARLY_FB +
			    (early_row * EARLY_CELL_H + gy * EARLY_SCALE + sy) * EARLY_STRIDE +
			    early_col * EARLY_CELL_W;
			for (unsigned int gx = 0; gx < 8; gx++) {
				uint32_t pixel = (glyph[gy] & (1u << gx)) ? 0xffffffffu : 0xff000000u;
				for (unsigned int sx = 0; sx < EARLY_SCALE; sx++) {
					line[gx * EARLY_SCALE + sx] = pixel;
				}
			}
		}
	}
	early_col++;
}

static void
sweet_early_string(const char *s)
{
	while (*s) {
		sweet_early_putc(*s++);
	}
}

void
sweet_early_mark(unsigned int stage, const char *label)
{
	if (early_disabled || stage > 20) {
		return;
	}
	if (!early_console_attached) {
		uint32_t color = 0xff00ff00u | ((stage & 7u) * 32u << 16);
		for (unsigned int y = EARLY_HEIGHT - 32; y < EARLY_HEIGHT; y++) {
			for (unsigned int x = stage * 48; x < (stage + 1) * 48; x++) {
				EARLY_FB[y * EARLY_STRIDE + x] = color;
			}
		}
		__asm__ volatile("dsb sy" ::: "memory");
	}
	sweet_early_string("SWEET EARLY ");
	if (stage >= 10) {
		sweet_early_putc((char)('0' + stage / 10));
	}
	sweet_early_putc((char)('0' + stage % 10));
	sweet_early_string(": ");
	sweet_early_string(label);
	sweet_early_putc('\n');
}

void
sweet_early_panic(const char *fmt, va_list *args)
{
	if (early_disabled || early_panicking) {
		return;
	}
	early_panicking = 1;
	sweet_early_string("\nSWEET EARLY PANIC: ");
	va_list copy;
	va_copy(copy, *args);
	_doprnt(fmt, &copy, sweet_early_putc, 16);
	va_end(copy);
	sweet_early_putc('\n');
	__asm__ volatile("dsb sy" ::: "memory");
}

void
sweet_early_relocate(uint64_t base)
{
	sweet_early_mark(8, "leaving bootstrap TTBR0");
	early_fb = (volatile uint32_t *)(uintptr_t)base;
	__asm__ volatile("dsb sy" ::: "memory");
	sweet_early_mark(9, "kernel framebuffer VA live");
}

void
sweet_early_disable(void)
{
	if (!early_console_attached) {
		for (unsigned int y = EARLY_HEIGHT - 32; y < EARLY_HEIGHT; y++) {
			volatile uint32_t *line = EARLY_FB + y * EARLY_STRIDE;
			for (unsigned int x = 0; x < EARLY_STRIDE; x++) {
				line[x] = 0xff000000u;
			}
		}
		__asm__ volatile("dsb sy" ::: "memory");
	}
	early_disabled = 1;
	__asm__ volatile("dsb sy" ::: "memory");
}

/*
 * Take over console text when the standard console is missing: no PE video
 * (vcattach) and/or graphics-boot paused it. Clear the LK splash and stage
 * bars once, then mirror console bytes through the ISO-font renderer.
 */
void
sweet_early_console_attach(void)
{
	if (early_disabled || early_console_attached) {
		return;
	}
	for (unsigned int y = 0; y < EARLY_HEIGHT; y++) {
		volatile uint32_t *line = EARLY_FB + y * EARLY_STRIDE;
		for (unsigned int x = 0; x < EARLY_STRIDE; x++) {
			line[x] = 0xff000000u;
		}
	}
	__asm__ volatile("dsb sy" ::: "memory");
	early_row = early_col = 0;
	early_started = 1;
	early_console_attached = 1;
	sweet_early_string("SWEET CONSOLE: early framebuffer console attached\n");
}

void
sweet_early_console_write(const char *s, int size)
{
	if (!early_console_attached || early_disabled) {
		return;
	}
	while (size-- > 0) {
		sweet_early_putc(*s++);
	}
}
#endif /* SWEET */
