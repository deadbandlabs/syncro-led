// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright 2026 Deadband Inc.
/*
 * led-dma: hardware-timed patterns for the Syncro RGB status LED
 *
 * TIM1 CH1-3 drive the common-anode LED as G, B, R, with inverted outputs.
 * On every TIM1 update, a DMA2 burst copies the next {CCR1, CCR2, CCR3}
 * entry of a circular table into the timer. Patterns run with no CPU, IRQ or
 * kernel driver involvement. This process only rewrites the table and the
 * repetition counter (step rate) on a command. The last pattern keeps running
 * after exit, until cleared or the board resets.
 *
 * Peripheral ownership between U-Boot, the kernel and this process
 * (overlay/board/dts/parent-{u-boot,linux}.dtsi):
 *
 *  - TIM1: U-Boot starts the PWM via pwm-leds (dim white) and leaves it
 *    running. Linux has no LED device and never touches TIM1 or its pin mux.
 *    The boot status holds until the first pattern starts.
 *
 *    pwm-stm32 must still stay bound, with no consumers. The stm32-timers
 *    MFD regmap gates TIM1_K after each register access. Only the pwm probe
 *    holds a clock ref (one per channel U-Boot left enabled). The pwm node
 *    must not have pinctrl. pinctrl probes late (~1 s, after OP-TEE), and the
 *    device link defers pwm until then. That freezes TIM1, seen as a ~150 ms
 *    blip at kernel start.
 *
 *    Writes through /sys/class/pwm will clobber TIM1. The pwm-stm32 suspend
 *    hook returns -EBUSY with channels on (syncro has SUSPEND=n).
 *
 *  - DMA2: disabled in the kernel DT. This process enables its clock in RCC.
 *
 *  - DMAMUX1: owned by the kernel for other peripherals, with DMA1 as its
 *    only dma-master. stm32-dmamux then allocates only channels 0-7 (ch N
 *    feeds DMA1 stream N) and skips the mux reset. We use ch8, feeding DMA2
 *    stream 0.
 *
 *    Runtime PM gates the DMAMUX1 clock while idle. That can't freeze the
 *    LED: clearing DMAMUX1EN mid-pattern left routed requests flowing. The
 *    clock is only needed for the C8CR write at setup.
 *
 *  - Table: in the no-map led_dma reserved-memory region at BUF_BASE. It sits
 *    outside System RAM, and /dev/mem maps it uncached. DMA always sees the
 *    latest CPU writes.
 *
 * Commands are read one per line from CTL_PATH. The newest wins and older
 * pending lines are dropped:
 *
 *   off
 *   SHAPE COLOR [MS] [@EDGE]
 *   seq MS:[SHAPE:]COLOR ... [@EDGE]
 *
 * COLOR (#rgb or #rrggbb) sets each channel's peak duty. @EDGE ramps edges
 * over that % of the period. Gamma applies to the shape's brightness curve.
 */

#define _FILE_OFFSET_BITS 64	/* BUF_BASE is above INT32_MAX */

#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#define TIM1_BASE	0x44000000u
#define DMA2_BASE	0x48001000u	/* DMAMUX1 at +0x1000 */
#define RCC_BASE	0x50000000u
#define BUF_BASE	0xccffc000u	/* led_dma reserved-memory in parent-linux.dtsi */
#define BUF_SIZE	0x4000u

/* drivers/clk/stm32/stm32mp13_rcc.h (set-only registers, no RMW) */
#define RCC_MP_APB2ENSETR	0x708
#define RCC_TIM1EN		(1u << 0)
#define RCC_MP_AHB2ENSETR	0x750
#define RCC_DMA2EN		(1u << 1)
#define RCC_DMAMUX1EN		(1u << 2)

/* include/linux/mfd/stm32-timers.h; PWM setup is U-Boot's (tim_check()) */
#define TIM_CR1		0x00
#define TIM_DIER	0x0c
#define TIM_PSC		0x28
#define TIM_ARR		0x2c
#define TIM_RCR		0x30
#define TIM_CCR1	0x34
#define TIM_DCR		0x48
#define TIM_DMAR	0x4c
#define TIM_CR1_CEN	(1u << 0)
#define TIM_DIER_UDE	(1u << 8)
/* Burst of 3 transfers (DBL = 2) starting at CCR1 (DBA = offset / 4) */
#define TIM_DCR_CCR1_3	((2u << 8) | (TIM_CCR1 / 4))

/* drivers/dma/stm32/stm32-dma.c, DMA2 stream 0 */
#define DMA_LIFCR	0x08
#define DMA_S0_FLAGS	0x3du	/* TCIF HTIF TEIF DMEIF FEIF */
#define DMA_S0CR	0x10
#define DMA_S0NDTR	0x14
#define DMA_S0PAR	0x18
#define DMA_S0M0AR	0x1c
#define DMA_S0FCR	0x24
#define DMA_SCR_EN	(1u << 0)
#define DMA_SCR_M2P	(1u << 6)
#define DMA_SCR_CIRC	(1u << 8)
#define DMA_SCR_MINC	(1u << 10)
#define DMA_SCR_SIZE(s)	((s) << 11 | (s) << 13)	/* PSIZE = MSIZE (direct mode) */
#define DMA_SCR_PL_HIGH	(2u << 16)

/* drivers/dma/stm32/stm32-dmamux.c; ch8 feeds DMA2 stream 0 */
#define DMAMUX_C8CR	(0x1000 + 4 * 8)
#define DMAREQ_TIM1_UP	15	/* stm32mp131.dtsi timers1 "up" */

#define STEPS		1024	/* table entries per pattern period */
#define GAMMA		2.2
#define ARR		10444	/* TIM1 ARR: 208.9 MHz / 20 kHz, PSC 0 */
#define MAX_MS		3355000u	/* longest period REP can express (STEPS*65536/20k) */
#define EDGE_MAX_PCT	50	/* longest allowed edge ramp, % of the period */
#define TIM1_CLK_HZ	208900000ul	/* tim1_k with the syncro clock tree */
#define CTL_DIR		"/run/led-dma"
#define CTL_PATH	CTL_DIR "/ctl"

_Static_assert(STEPS * 3 * 2 <= BUF_SIZE, "pattern table is larger than BUF_SIZE");

enum shape {
	SOLID, BLINK, BLINK2, BLINK3, HUE,
	SEQ,
};
static const char *const shape_names[] = {
	[SOLID] = "solid", [BLINK] = "blink", [BLINK2] = "blink2",
	[BLINK3] = "blink3", [HUE] = "hue",
};
#define NSHAPES	(sizeof(shape_names) / sizeof(*shape_names))

/* One MS:[SHAPE:]COLOR step of a `seq` command */
struct step {
	unsigned int ms;
	unsigned int rgb[3];
	enum shape shape;	/* SOLID without a SHAPE: prefix */
};

#define SEQ_MAX	32

struct cmd {
	enum shape shape;
	unsigned int rgb[3];
	unsigned int period_ms;
	int edge_pct;		/* -1 = use -e */
	unsigned int nseq;
	struct step seq[SEQ_MAX];
};

static volatile uint32_t *tim, *dma, *rcc;
static volatile uint16_t *table;
static double edge = 0.02;	/* edge ramp length, fraction of the period */
static unsigned long tim_clk;

static uint32_t rd(volatile uint32_t *base, unsigned int off)
{
	return base[off / 4];
}

static void wr(volatile uint32_t *base, unsigned int off, uint32_t val)
{
	base[off / 4] = val;
}

static void die(const char *what)
{
	perror(what);
	exit(1);
}

static double tri(double x)
{
	x -= floor(x);
	return 1 - fabs(2 * x - 1);
}

/* Channel order in the burst: CCR1 = G, CCR2 = B, CCR3 = R */
static const int ch_rgb[3] = { 1, 2, 0 };

/* hue rotation: G, B, R start 120 degrees apart */
static const double phase[3] = { 1 / 3.0, 2 / 3.0, 0 };

/* Per-channel level 0-1 at phase t, for named shapes only (no nested seq) */
static void envelope(enum shape s, double t, double lv[3])
{
	unsigned int i;

	switch (s) {
	case HUE:
		for (i = 0; i < 3; i++)
			lv[i] = tri(t + phase[i]);
		break;
	case BLINK:
		lv[0] = lv[1] = lv[2] = t < 0.5;
		break;
	case BLINK2:
		lv[0] = lv[1] = lv[2] = t < 0.15 || (t >= 0.35 && t < 0.5);
		break;
	case BLINK3:
		lv[0] = lv[1] = lv[2] = t < 0.12 || (t >= 0.24 && t < 0.36) ||
					   (t >= 0.48 && t < 0.6);
		break;
	case SOLID:
	default:
		lv[0] = lv[1] = lv[2] = 1;
		break;
	}
}

/*
 * Duty 0-1 per burst channel at phase t in [0, 1).
 * Each seq step plays its shape over its own slice of the period.
 */
static void pattern(const struct cmd *c, double t, double v[3])
{
	const unsigned int *rgb = c->rgb;
	enum shape sh = c->shape;
	double lv[3];
	unsigned int i;

	if (sh == SEQ) {
		double pos = t * c->period_ms, acc = 0;
		unsigned int s;

		for (s = 0; s + 1 < c->nseq && pos >= acc + c->seq[s].ms; s++)
			acc += c->seq[s].ms;
		sh = c->seq[s].shape;
		rgb = c->seq[s].rgb;
		t = (pos - acc) / c->seq[s].ms;
	}

	envelope(sh, t, lv);
	for (i = 0; i < 3; i++)
		v[i] = pow(lv[i], GAMMA) * rgb[ch_rgb[i]] / 255.0;
}

static const char *skip_ws(const char *p)
{
	while (*p == ' ' || *p == '\t')
		p++;
	return p;
}

/* #rgb or #rrggbb, '#' optional; returns bytes consumed, 0 if malformed */
static int parse_color(const char *s, unsigned int rgb[3])
{
	unsigned int r, g, b;
	const char *d = s;
	int n = 0;

	if (*s == '#')
		s++;
	while (isxdigit((unsigned char)s[n]))
		n++;
	if ((n != 3 && n != 6) || (s[n] && !strchr(" \t", s[n])))
		return 0;
	if (n == 3) {
		if (sscanf(s, "%1x%1x%1x", &r, &g, &b) != 3)
			return 0;
		r *= 17;
		g *= 17;
		b *= 17;
	} else if (sscanf(s, "%2x%2x%2x", &r, &g, &b) != 3) {
		return 0;
	}
	rgb[0] = r;
	rgb[1] = g;
	rgb[2] = b;
	return (int)(s - d) + n;
}

/* Trailing @EDGE, must be the last field */
static int parse_edge(const char **pp, struct cmd *c)
{
	const char *p = *pp;
	unsigned int pct;
	int n;

	if (*p != '@' || sscanf(p + 1, "%u%n", &pct, &n) != 1 ||
	    pct > EDGE_MAX_PCT)
		return -1;
	if (*skip_ws(p + 1 + n))
		return -1;
	c->edge_pct = pct;
	*pp = p + 1 + n;
	return 0;
}

/* Steps after "seq", sum is the period */
static int parse_seq(const char *p, struct cmd *c)
{
	unsigned int ms, i;
	int n;

	for (;;) {
		p = skip_ws(p);
		if (!*p)
			break;
		if (*p == '@') {
			if (parse_edge(&p, c))
				return -1;
			break;
		}
		if (c->nseq >= SEQ_MAX)
			return -1;
		if (sscanf(p, "%u%n", &ms, &n) != 1 || p[n] != ':')
			return -1;
		p += n + 1;
		if (!ms || ms > MAX_MS)
			return -1;
		/* Optional SHAPE: prefix; no shape name is valid hex */
		c->seq[c->nseq].shape = SOLID;
		for (i = 0; i < NSHAPES; i++) {
			size_t l = strlen(shape_names[i]);

			if (!strncmp(p, shape_names[i], l) && p[l] == ':') {
				c->seq[c->nseq].shape = i;
				p += l + 1;
				break;
			}
		}
		n = parse_color(p, c->seq[c->nseq].rgb);
		if (!n)
			return -1;
		p += n;
		c->seq[c->nseq].ms = ms;
		c->nseq++;
	}
	if (!c->nseq)
		return -1;

	c->shape = SEQ;
	c->period_ms = 0;
	for (i = 0; i < c->nseq; i++)
		c->period_ms += c->seq[i].ms;
	return c->period_ms <= MAX_MS ? 0 : -1;
}

static int parse_cmd(const char *line, struct cmd *c)
{
	char shape[16];
	const char *p;
	unsigned int i;
	int n;

	memset(c, 0, sizeof(*c));
	c->period_ms = 1000;
	c->edge_pct = -1;
	if (sscanf(line, "%15s%n", shape, &n) != 1)
		return -1;
	p = skip_ws(line + n);

	if (!strcmp(shape, "off"))
		return *p ? -1 : 0;
	if (!strcmp(shape, "seq"))
		return parse_seq(p, c);

	for (i = 0; i < NSHAPES; i++)
		if (!strcmp(shape, shape_names[i]))
			break;
	if (i == NSHAPES)
		return -1;
	c->shape = i;

	n = parse_color(p, c->rgb);
	if (!n)
		return -1;
	p = skip_ws(p + n);
	if (*p && *p != '@') {
		if (sscanf(p, "%u%n", &c->period_ms, &n) != 1)
			return -1;
		p = skip_ws(p + n);
	}
	if (*p && parse_edge(&p, c))
		return -1;
	return c->period_ms >= 1 && c->period_ms <= MAX_MS ? 0 : -1;
}

/* duty[step * 3 + burst channel] */
static double duty[STEPS * 3];

/*
 * Build duty[] from the envelopes, then slew-limit edges to peak/(edge*STEPS)
 */
static void fill(const struct cmd *c)
{
	double v[3], pk[3] = { 0, 0, 0 }, ramp;
	unsigned int i, k, pass;

	for (i = 0; i < STEPS; i++) {
		pattern(c, (double)i / STEPS, v);
		for (k = 0; k < 3; k++) {
			duty[i * 3 + k] = v[k];
			if (v[k] > pk[k])
				pk[k] = v[k];
		}
	}

	if ((ramp = c->edge_pct < 0 ? edge : c->edge_pct / 100.0) <= 0)
		return;

	for (pass = 0; pass < 2; pass++)
		for (i = 0; i < STEPS; i++) {
			unsigned int prev = (i + STEPS - 1) % STEPS;

			for (k = 0; k < 3; k++) {
				double md = pk[k] / (ramp * STEPS);
				double d = duty[i * 3 + k] - duty[prev * 3 + k];

				if (d > md)
					duty[i * 3 + k] = duty[prev * 3 + k] + md;
				else if (d < -md)
					duty[i * 3 + k] = duty[prev * 3 + k] - md;
			}
		}
}

/*
 * Write duty[] into the table from `start` onward, ahead of the DMA. `start`
 * gets the phase closest to `cur`, the brightest channel's duty now, to keep
 * the jump small. seq starts at its first step.
 */
static void emit(const struct cmd *c, unsigned int start, double cur, uint32_t arr)
{
	unsigned int i, k, best = 0;
	double err, best_err = 2;

	if (c->shape != SEQ)
		for (i = 0; i < STEPS; i++) {
			double mx = 0;

			for (k = 0; k < 3; k++)
				if (duty[i * 3 + k] > mx)
					mx = duty[i * 3 + k];
			if ((err = fabs(mx - cur)) < best_err) {
				best_err = err;
				best = i;
			}
		}

	for (k = 0; k < STEPS; k++) {
		unsigned int e = (start + k) % STEPS;
		const double *d = &duty[((best + k) % STEPS) * 3];

		for (i = 0; i < 3; i++)
			table[e * 3 + i] = lround(d[i] * (arr + 1));
	}
	__sync_synchronize();
}

/* Repetition count for STEPS updates to span the pattern period */
static uint32_t rep_for(const struct cmd *c, uint32_t psc, uint32_t arr)
{
	double pwm_hz = (double)tim_clk / ((psc + 1.0) * (arr + 1.0));
	long rep = lround(pwm_hz * c->period_ms / 1000 / STEPS) - 1;

	return rep < 0 ? 0 : rep > 0xffff ? 0xffff : rep;
}

static void read_clk(void)
{
	FILE *f;

	if (tim_clk)
		return;
	tim_clk = TIM1_CLK_HZ;
	f = fopen("/sys/kernel/debug/clk/tim1_k/clk_rate", "r");
	if (f) {
		if (fscanf(f, "%lu", &tim_clk) != 1 || !tim_clk)
			tim_clk = TIM1_CLK_HZ;
		fclose(f);
	}
}

/* Brightest channel's current duty, 0-1 */
static double current_level(void)
{
	uint32_t arr = rd(tim, TIM_ARR), max = 0, v;
	unsigned int i;

	for (i = 0; i < 3; i++) {
		v = rd(tim, TIM_CCR1 + 4 * i);
		if (v > max)
			max = v;
	}
	return max >= arr + 1 ? 1 : (double)max / (arr + 1);
}

/* Entry the DMA reads after the one in flight */
static unsigned int next_entry(void)
{
	uint32_t done = 3 * STEPS - rd(dma, DMA_S0NDTR);

	return (done / 3 + 1) % STEPS;
}

/*
 * Rebuild the table from `c` and set the step rate. With `live`, match the
 * running stream's phase. Sample it after fill() (longer than one step).
 */
static void seed(const struct cmd *c, int live)
{
	uint32_t arr = rd(tim, TIM_ARR);
	unsigned int start;
	double cur;

	fill(c);
	start = live ? next_entry() : 0;
	/* Start with the current the as last value left in TIM1 */
	cur = current_level();
	emit(c, start, cur, arr);
	/* RCR is preloaded: the new step rate starts at the next update */
	wr(tim, TIM_RCR, rep_for(c, rd(tim, TIM_PSC), arr));
}

/* Verify U-Boot muxes the pins. Without its PWM there is no LED! */
static void tim_check(void)
{
	if (!(rd(tim, TIM_CR1) & TIM_CR1_CEN) || !rd(tim, TIM_ARR)) {
		fprintf(stderr,
			"led-dma: TIM1 not running; U-Boot must leave the PWM on\n");
		exit(1);
	}
}

static uint32_t scr_cfg(void)
{
	return DMA_SCR_M2P | DMA_SCR_CIRC | DMA_SCR_MINC |
	       DMA_SCR_SIZE(1) | DMA_SCR_PL_HIGH;
}

/* True if a previous instance's stream is still running */
static int dma_running(void)
{
	return rd(dma, DMA_S0CR) == (scr_cfg() | DMA_SCR_EN) &&
	       rd(dma, DMA_S0M0AR) == BUF_BASE &&
	       rd(dma, DMA_S0PAR) == TIM1_BASE + TIM_DMAR &&
	       rd(dma, DMAMUX_C8CR) == DMAREQ_TIM1_UP &&
	       rd(tim, TIM_DCR) == TIM_DCR_CCR1_3 &&
	       (rd(tim, TIM_DIER) & TIM_DIER_UDE);
}

static void dma_start(const struct cmd *c)
{
	int i;

	tim_check();

	wr(tim, TIM_DIER, rd(tim, TIM_DIER) & ~TIM_DIER_UDE);
	wr(dma, DMA_S0CR, 0);
	for (i = 0; rd(dma, DMA_S0CR) & DMA_SCR_EN; i++)
		if (i > 1000000) {
			fprintf(stderr, "led-dma: DMA2 stream 0 won't stop\n");
			exit(1);
		}
	wr(dma, DMA_LIFCR, DMA_S0_FLAGS);

	/* Fill the table first */
	seed(c, 0);

	wr(dma, DMA_S0PAR, TIM1_BASE + TIM_DMAR);
	wr(dma, DMA_S0M0AR, BUF_BASE);
	wr(dma, DMA_S0NDTR, 3 * STEPS);
	wr(dma, DMA_S0FCR, 0);
	wr(dma, DMA_S0CR, scr_cfg());
	wr(dma, DMAMUX_C8CR, DMAREQ_TIM1_UP);
	wr(tim, TIM_DCR, TIM_DCR_CCR1_3);
	wr(dma, DMA_S0CR, scr_cfg() | DMA_SCR_EN);
	wr(tim, TIM_DIER, rd(tim, TIM_DIER) | TIM_DIER_UDE);
}

/* Adopt a running stream, else start one (also after a DMA error clears EN) */
static void run(const struct cmd *c)
{
	if (dma_running())
		seed(c, 1);
	else
		dma_start(c);
}

static volatile void *map(int fd, off_t base, size_t len)
{
	void *p = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, base);

	if (p == MAP_FAILED)
		die("mmap /dev/mem");
	return p;
}

static void handle(const char *line)
{
	struct cmd c;

	if (parse_cmd(line, &c)) {
		fprintf(stderr, "led-dma: bad command: %s\n", line);
		return;
	}
	run(&c);
}

/* Copy a complete line into `last`; 1 if copied */
static int capture(char *last, const char *acc, size_t len, int drop)
{
	if (!len || drop)
		return 0;
	memcpy(last, acc, len);
	last[len] = '\0';
	return 1;
}

/* Mailbox FIFO: drain everything pending, act on the last line only */
static void serve(void)
{
	char chunk[512], acc[1024], last[1024];
	size_t len = 0;
	ssize_t n, i;
	int fd, got, drop;

	if (mkdir(CTL_DIR, 0755) && errno != EEXIST)
		die(CTL_DIR);
	unlink(CTL_PATH);
	if (mkfifo(CTL_PATH, 0620))
		die(CTL_PATH);
	/* O_RDWR holds a writer open, poll then never sees a hangup */
	fd = open(CTL_PATH, O_RDWR | O_NONBLOCK);
	if (fd < 0)
		die(CTL_PATH);

	for (;;) {
		struct pollfd p = { .fd = fd, .events = POLLIN };

		if (poll(&p, 1, -1) < 0) {
			if (errno == EINTR)
				continue;
			die("poll");
		}
		got = 0;
		drop = 0;
		while ((n = read(fd, chunk, sizeof(chunk))) > 0) {
			for (i = 0; i < n; i++) {
				if (chunk[i] != '\n') {
					/* Overlong lines are dropped, not truncated */
					if (len < sizeof(acc) - 1)
						acc[len++] = chunk[i];
					else
						drop = 1;
					continue;
				}
				got |= capture(last, acc, len, drop);
				len = 0;
				drop = 0;
			}
		}
		/* Writes up to PIPE_BUF are atomic. A leftover is a final line without \n. */
		got |= capture(last, acc, len, drop);
		len = 0;
		drop = 0;
		if (got)
			handle(last);
	}
}

/* Host-side check: print the table for a command without touching hardware */
static int dump(const struct cmd *c)
{
	unsigned int i;

	table = calloc(3 * STEPS, sizeof(*table));
	if (!table)
		die("calloc");
	fill(c);
	emit(c, 0, 0, ARR);
	printf("# arr %u rep %u\n", ARR, rep_for(c, 0, ARR));
	for (i = 0; i < 3 * STEPS; i += 3)
		printf("%u %u %u\n", table[i + 2], table[i], table[i + 1]);
	return 0;
}

static void usage(void)
{
	fprintf(stderr,
		"usage: led-dma [-k TIM1_HZ] [-e PCT] [-d] [COMMAND]\n"
		"  -k  TIM1 kernel clock (default: debugfs, else %lu)\n"
		"  -e  ramp edges over PCT%% of the period (default: 2, 0 = hard)\n"
		"  -d  print the table (R G B per step) for COMMAND and exit\n"
		"COMMAND: off | solid|blink|blink2|blink3|hue COLOR [MS] [@EDGE%%]\n"
		"         seq MS:[SHAPE:]COLOR [...] [@EDGE%%]\n"
		"COLOR: #rgb or #rrggbb, e.g. blink #c8c8c8 7000 @40\n"
		"EDGE:  edge ramp in %% of the period (0-%d)\n"
		"Plays COMMAND (else keeps the current LED state), then reads\n"
		"the same commands from " CTL_PATH "\n",
		TIM1_CLK_HZ, EDGE_MAX_PCT);
	exit(2);
}

int main(int argc, char **argv)
{
	const char *boot = NULL;
	struct cmd c;
	int opt, do_dump = 0, fd;

	while ((opt = getopt(argc, argv, "k:e:d")) != -1) {
		switch (opt) {
		case 'e': {
			char *end;

			edge = strtod(optarg, &end) / 100;
			if (end == optarg || *end || edge < 0 ||
			    edge > EDGE_MAX_PCT / 100.0)
				usage();
			break;
		}
		case 'k':
			tim_clk = strtoul(optarg, NULL, 0);
			if (!tim_clk)
				usage();
			break;
		case 'd':
			do_dump = 1;
			break;
		default:
			usage();
		}
	}
	if (optind < argc - 1)
		usage();
	if (optind < argc)
		boot = argv[optind];
	if (do_dump && !boot)
		usage();
	if (boot && parse_cmd(boot, &c)) {
		fprintf(stderr, "led-dma: bad command: %s\n", boot);
		usage();
	}
	if (do_dump) {
		tim_clk = tim_clk ? tim_clk : TIM1_CLK_HZ;
		return dump(&c);
	}
	read_clk();
	fd = open("/dev/mem", O_RDWR | O_SYNC);
	if (fd < 0)
		die("/dev/mem");
	tim = map(fd, TIM1_BASE, 0x1000);
	dma = map(fd, DMA2_BASE, 0x2000);
	rcc = map(fd, RCC_BASE, 0x1000);
	table = map(fd, BUF_BASE, BUF_SIZE);
	close(fd);

	wr(rcc, RCC_MP_APB2ENSETR, RCC_TIM1EN);
	/* DMAMUX1 may be runtime-suspended; clock it for the C8CR write */
	wr(rcc, RCC_MP_AHB2ENSETR, RCC_DMA2EN | RCC_DMAMUX1EN);

	if (boot)
		run(&c);
	serve();
}
