// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright 2026 Deadband Inc.
/*
 * led-dma: hardware-timed patterns for the Deadband Labs Syncro RGB LEDs.
 *
 * How it works:
 *
 *   Each LED group has a timer, a DMA2 stream and a circular pattern
 *   table. On every timer update, DMA2 copies the next {CCR1, CCR2, CCR3}
 *   entry into the timer. The pattern runs entirely in hardware: no CPU,
 *   no IRQ, no kernel driver.
 *
 *   This process only steps in when a command arrives to rewrite the
 *   table and the repetition counter (which sets the step rate). After it
 *   exits, the last pattern keeps running until cleared or on reset.
 *
 * LED groups:
 *
 *   status  D12      TIM1 CH1-3 (G, B, R)            DMA2 stream 0
 *   accent  D16-D18  TIM8 CH1N/CH2N/CH3N (G, B, R)   DMA2 stream 1
 *
 *   Both groups are common anode, active-low (inverted) output.
 *
 * Owners:
 *
 *   U-Boot, the kernel and this process share the below listed peripherals.
 *   The split is set up in overlay/board/dts/parent-{u-boot,linux}.dtsi:
 *
 *   TIM1     U-Boot sets up PWM, this process adds DMA on top
 *   TIM8     this process
 *   DMA2     this process
 *   DMAMUX1  Linux, borrowing two unused channels
 *   tables   this process, in reserved memory
 *
 *   TIM1 (status)
 *     U-Boot's pwm-leds sets the pin mux and starts the PWM. This never
 *     reprograms that peripheral; instead it only adds the DMA burst and
 *     step rate on top, and refuse to start if the PWM isn't running.
 *
 *     Linux has no LED device for it, but pwm-stm32 must stay bound with
 *     no consumers. The stm32-timers MFD regmap gates TIM1_K after every
 *     access, and only the pwm probe holds clock references (one per U-Boot
 *     channel) to keep the timer running.
 *
 *     Things that can break it:
 *     - pinctrl on the pwm node. pinctrl probes late (~1 s, after OP-TEE)
 *       and the device link defers pwm until then, freezing TIM1 for a
 *       ~150 ms blip.
 *     - Writes through /sys/class/pwm, which clobber TIM1.
 *     - Suspend: pwm-stm32 returns -EBUSY with channels on. As a USB bus
 *       powered device, syncro-os sets SUSPEND=n.
 *
 *   TIM8 (accent)
 *     The kernel DT only muxes the three pads to TIM8 (AF3), via the MFD
 *     parent. Its pwm child stays disabled, nothing reads or gates TIM8
 *     after probe. This sets RCC_TIM8EN and programs the timer on the
 *     first accent command, so the accents stay dark until that time.
 *     Only the complementary outputs are used (CCxE = 0, CCxNE = 1).
 *
 *   DMA2
 *     Disabled in the kernel DT. This enables its clock in RCC.
 *
 *   DMAMUX1
 *     The kernel uses it for other peripherals, but DMA1 is its only
 *     dma-master. stm32-dmamux only hands out channels 0-7 (ch N feeds
 *     DMA1 stream N) and skips the mux reset. That leaves two channels
 *     for syncro-led:
 *
 *       ch8  TIM1 update  ->  DMA2 stream 0
 *       ch9  TIM8 update  ->  DMA2 stream 1
 *
 *     This only needs the DMAMUX1 clock for the channel register writes at
 *     setup. Runtime PM gating it while idle can't freeze the LEDs:
 *     clearing DMAMUX1EN mid-pattern left routed requests flowing.
 *
 *   Pattern tables
 *     Kept in the no-map led_dma reserved-memory region at BUF_BASE,
 *     status in the lower half, accent in the upper half. The region is
 *     outside System RAM, so /dev/mem maps it uncached and DMA always
 *     sees the latest writes.
 *
 * Commands:
 *
 *   One command per line, written to CTL_DIR "/status" or CTL_DIR
 *   "/accent". The two mailboxes are independent. If several lines are
 *   pending in one, only the newest is used.
 *
 *     off
 *     SHAPE COLOR [MS] [@EDGE]
 *     seq MS:[SHAPE:]COLOR ... [@EDGE]
 *
 *   COLOR is #rgb or #rrggbb and sets each channel's peak duty. @EDGE
 *   ramps edges over that percentage of the period. Gamma is applied to
 *   the shape's brightness curve.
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
#define TIM8_BASE	0x44001000u
#define DMA2_BASE	0x48001000u	/* DMAMUX1 at +0x1000 */
#define RCC_BASE	0x50000000u
#define BUF_BASE	0xccffc000u	/* led_dma reserved-memory in parent-linux.dtsi */
#define BUF_SIZE	0x4000u

/* drivers/clk/stm32/stm32mp13_rcc.h (set-only registers, no RMW) */
#define RCC_MP_APB2ENSETR	0x708
#define RCC_TIM1EN		(1u << 0)
#define RCC_TIM8EN		(1u << 1)
#define RCC_MP_AHB2ENSETR	0x750
#define RCC_DMA2EN		(1u << 1)
#define RCC_DMAMUX1EN		(1u << 2)

/* include/linux/mfd/stm32-timers.h; TIM1 PWM setup is U-Boot's (tim_ready()) */
#define TIM_CR1		0x00
#define TIM_DIER	0x0c
#define TIM_EGR		0x14
#define TIM_CCMR1	0x18
#define TIM_CCMR2	0x1c
#define TIM_CCER	0x20
#define TIM_PSC		0x28
#define TIM_ARR		0x2c
#define TIM_RCR		0x30
#define TIM_CCR1	0x34
#define TIM_BDTR	0x44
#define TIM_DCR		0x48
#define TIM_DMAR	0x4c
#define TIM_CR1_CEN	(1u << 0)
#define TIM_CR1_ARPE	(1u << 7)
#define TIM_DIER_UDE	(1u << 8)
#define TIM_EGR_UG	(1u << 0)
#define TIM_BDTR_MOE	(1u << 15)
/* Burst of 3 transfers (DBL = 2) starting at CCR1 (DBA = offset / 4) */
#define TIM_DCR_CCR1_3	((2u << 8) | (TIM_CCR1 / 4))
/* One channel's CCMR byte: PWM mode 1 (OCxM = 110) with preload */
#define TIM_OC_PWM1_PE	((6u << 4) | (1u << 3))
/* One channel's CCER nibble: complementary output only, inverted */
#define TIM_CCER_CHN	((1u << 2) | (1u << 3))

/* drivers/dma/stm32/stm32-dma.c, DMA2 streams 0 and 1 */
#define DMA_LIFCR		0x08
#define DMA_SFLAGS(s)		(0x3du << (6 * (s)))	/* TCIF HTIF TEIF DMEIF FEIF */
#define DMA_SCR(s)		(0x10 + 0x18 * (s))
#define DMA_SNDTR(s)		(0x14 + 0x18 * (s))
#define DMA_SPAR(s)		(0x18 + 0x18 * (s))
#define DMA_SM0AR(s)		(0x1c + 0x18 * (s))
#define DMA_SFCR(s)		(0x24 + 0x18 * (s))
#define DMA_SCR_EN		(1u << 0)
#define DMA_SCR_M2P		(1u << 6)
#define DMA_SCR_CIRC		(1u << 8)
#define DMA_SCR_MINC		(1u << 10)
#define DMA_SCR_SIZE(s)		((s) << 11 | (s) << 13)	/* PSIZE = MSIZE (direct mode) */
#define DMA_SCR_PL_HIGH		(2u << 16)
#define DMA_SCR_CFG		(DMA_SCR_M2P | DMA_SCR_CIRC | DMA_SCR_MINC | \
				 DMA_SCR_SIZE(1) | DMA_SCR_PL_HIGH)

/* drivers/dma/stm32/stm32-dmamux.c; ch8 feeds DMA2 stream 0, ch9 stream 1 */
#define DMAMUX_CCR(ch)		(0x1000 + 4 * (ch))
#define DMAREQ_TIM1_UP		15	/* stm32mp131.dtsi timers1 "up" */
#define DMAREQ_TIM8_UP		51	/* stm32mp131.dtsi timers8 "up" */

#define STEPS		1024	    /* table entries per pattern period */
#define TABLE_SIZE	(3 * STEPS * 2)	/* bytes per table */
#define GAMMA		2.2
#define ARR		10444	        /* TIMx ARR: 208.9 MHz / 20 kHz, PSC 0 */
#define MAX_MS		3355000u    /* longest period REP can express (STEPS*65536/20k) */
#define EDGE_MAX_PCT	50	    /* longest allowed edge ramp, % of the period */
#define TIM_CLK_HZ	208900000ul	/* tim1_k/tim8_k (timg2_ck) with the syncro clock tree */
#define CTL_DIR		"/run/led-dma"
#define STATUS_CTL	CTL_DIR "/status"
#define ACCENT_CTL	CTL_DIR "/accent"

#define STATUS_STREAM	0
#define ACCENT_STREAM	1

_Static_assert(TABLE_SIZE <= BUF_SIZE / 2, "two pattern tables must fit in BUF_SIZE");
_Static_assert(ACCENT_STREAM < 4, "stream flag clear assumes a stream in LIFCR");

enum shape {
	SOLID, BLINK, BLINK2, BLINK3, HUE,
	SEQ,
};
static const char *const shape_names[] = {
	[SOLID] = "solid", [BLINK] = "blink", [BLINK2] = "blink2",
	[BLINK3] = "blink3", [HUE] = "hue",
};
#define NSHAPES	(sizeof(shape_names) / sizeof(*shape_names))

/* MS:[SHAPE:]COLOR step of a `seq` command */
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

/*
 * One LED group from Timer, DMA2 stream, DMAMUX channel and pattern table
 * RCC and DMA2 register blocks are shared between groups
 */
struct led {
	const char *ctl;	/* command FIFO */
	uint32_t tim_base;
	uint32_t table_base;
	unsigned int stream;	/* DMA2 stream */
	unsigned int mux;	/* DMAMUX1 channel */
	unsigned int req;	/* DMAMUX request line */
	int program;		/* program the timer: U-Boot left it alone */
	volatile uint32_t *tim;
	volatile uint16_t *table;
};

static struct led leds[] = {
	{
		.ctl = STATUS_CTL, .tim_base = TIM1_BASE, .table_base = BUF_BASE,
		.stream = STATUS_STREAM, .mux = 8, .req = DMAREQ_TIM1_UP,
	},
	{
		.ctl = ACCENT_CTL, .tim_base = TIM8_BASE,
		.table_base = BUF_BASE + BUF_SIZE / 2,
		.stream = ACCENT_STREAM, .mux = 9, .req = DMAREQ_TIM8_UP,
		.program = 1,
	},
};
#define NLEDS	(sizeof(leds) / sizeof(*leds))

static volatile uint32_t *dma, *rcc;
static double edge = 0.02;	/* edge ramp length, fraction of the period */
static unsigned long tim_clk;	/* -k override, 0 = read debugfs */

#define rd(base, off)		((base)[(off) / 4])
#define wr(base, off, val)	((base)[(off) / 4] = (val))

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
	return p + strspn(p, " \t");
}

/* #rgb or #rrggbb, '#' optional; returns bytes consumed, 0 if malformed */
static int parse_color(const char *s, unsigned int rgb[3])
{
	const char *fmt = "%2x%2x%2x", *d = s;
	unsigned int r, g, b;
	int n = 0;

	if (*s == '#')
		s++;
	while (isxdigit((unsigned char)s[n]))
		n++;
	if ((n != 3 && n != 6) || (s[n] && !strchr(" \t", s[n])))
		return 0;
	if (n == 3)
		fmt = "%1x%1x%1x";
	if (sscanf(s, fmt, &r, &g, &b) != 3)
		return 0;
	if (n == 3) {
		r *= 17;
		g *= 17;
		b *= 17;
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

/* Shape named by the `len` bytes at `s`, -1 if none (SEQ has no name) */
static int shape_of(const char *s, size_t len)
{
	unsigned int i;

	for (i = 0; i < NSHAPES; i++)
		if (!strncmp(s, shape_names[i], len) && !shape_names[i][len])
			return i;
	return -1;
}

/* Steps after "seq", sum is the period */
static int parse_seq(const char *p, struct cmd *c)
{
	unsigned int ms, s;
	int n, i;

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
		n = strcspn(p, ":");
		i = p[n] == ':' ? shape_of(p, n) : -1;
		if (i < 0)
			i = SOLID;
		else
			p += n + 1;
		c->seq[c->nseq].shape = i;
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
	for (s = 0; s < c->nseq; s++)
		c->period_ms += c->seq[s].ms;
	return c->period_ms <= MAX_MS ? 0 : -1;
}

static int parse_cmd(const char *line, struct cmd *c)
{
	char shape[16];
	const char *p;
	int n, sh;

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

	if ((sh = shape_of(shape, strlen(shape))) < 0)
		return -1;
	c->shape = sh;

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
 * Write duty[] into `table` from `start` onward, ahead of the DMA. `start`
 * gets the phase closest to the brightest channel's duty now `cur`, to keep
 * the jump as small as possible. seq starts at its first step.
 */
static void emit(const struct cmd *c, volatile uint16_t *table,
		 unsigned int start, double cur, uint32_t arr)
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

/* Both timers run off timg2_ck: -k wins, else debugfs, else the syncro default */
static void read_clk(void)
{
	FILE *f;

	if (tim_clk)
		return;
	tim_clk = TIM_CLK_HZ;
	f = fopen("/sys/kernel/debug/clk/tim1_k/clk_rate", "r");
	if (f) {
		if (fscanf(f, "%lu", &tim_clk) != 1 || !tim_clk)
			tim_clk = TIM_CLK_HZ;
		fclose(f);
	}
}

/* Brightest channel's current duty, 0-1 */
static double current_level(const struct led *l)
{
	uint32_t arr = rd(l->tim, TIM_ARR), max = 0, v;
	unsigned int i;

	for (i = 0; i < 3; i++) {
		v = rd(l->tim, TIM_CCR1 + 4 * i);
		if (v > max)
			max = v;
	}
	return max >= arr + 1 ? 1 : (double)max / (arr + 1);
}

/* Entry the DMA reads after the one in flight */
static unsigned int next_entry(const struct led *l)
{
	uint32_t done = 3 * STEPS - rd(dma, DMA_SNDTR(l->stream));

	return (done / 3 + 1) % STEPS;
}

/*
 * Rebuild the table from `c` and set the step rate. With `live`, match the
 * running stream's phase. Sample it after fill().
 */
static void seed(const struct led *l, const struct cmd *c, int live)
{
	uint32_t arr = rd(l->tim, TIM_ARR);
	unsigned int start;
	double cur;

	fill(c);
	start = live ? next_entry(l) : 0;
	/* Start at the brightness the last value left in the timer */
	cur = current_level(l);
	emit(c, l->table, start, cur, arr);
	/* RCR is preloaded: the new step rate starts at the next update */
	wr(l->tim, TIM_RCR, rep_for(c, rd(l->tim, TIM_PSC), arr));
}

/* Make sure the timer runs before any DMA request reaches it */
static void tim_ready(const struct led *l)
{
	unsigned int i;

	if ((rd(l->tim, TIM_CR1) & TIM_CR1_CEN) && rd(l->tim, TIM_ARR))
		return;
	if (!l->program) {
		/* Without U-Boot's PWM there is no LED */
		fprintf(stderr,
			"led-dma: TIM1 not running; U-Boot must leave the PWM on\n");
		exit(1);
	}

	/* TIM8: PWM mode 1 with preload, complementary outputs inverted */
	wr(rcc, RCC_MP_APB2ENSETR, RCC_TIM8EN);
	wr(l->tim, TIM_CR1, 0);
	wr(l->tim, TIM_PSC, 0);
	wr(l->tim, TIM_ARR, ARR);
	wr(l->tim, TIM_CCMR1, TIM_OC_PWM1_PE * 0x101);
	wr(l->tim, TIM_CCMR2, TIM_OC_PWM1_PE);
	wr(l->tim, TIM_CCER, TIM_CCER_CHN * 0x111);
	wr(l->tim, TIM_BDTR, TIM_BDTR_MOE);
	for (i = 0; i < 3; i++)
		wr(l->tim, TIM_CCR1 + 4 * i, 0);
	/* Latch the preloaded registers before the counter starts */
	wr(l->tim, TIM_EGR, TIM_EGR_UG);
	wr(l->tim, TIM_CR1, TIM_CR1_ARPE | TIM_CR1_CEN);
}

/* True if a previous instance's stream is still running */
static int dma_running(const struct led *l)
{
	return rd(dma, DMA_SCR(l->stream)) == (DMA_SCR_CFG | DMA_SCR_EN) &&
	       rd(dma, DMA_SM0AR(l->stream)) == l->table_base &&
	       rd(dma, DMA_SPAR(l->stream)) == l->tim_base + TIM_DMAR &&
	       rd(dma, DMAMUX_CCR(l->mux)) == l->req &&
	       rd(l->tim, TIM_DCR) == TIM_DCR_CCR1_3 &&
	       (rd(l->tim, TIM_DIER) & TIM_DIER_UDE);
}

static void dma_start(const struct led *l, const struct cmd *c)
{
	int i;

	tim_ready(l);

	wr(l->tim, TIM_DIER, rd(l->tim, TIM_DIER) & ~TIM_DIER_UDE);
	wr(dma, DMA_SCR(l->stream), 0);
	for (i = 0; rd(dma, DMA_SCR(l->stream)) & DMA_SCR_EN; i++)
		if (i > 1000000) {
			fprintf(stderr, "led-dma: DMA2 stream %u won't stop\n",
				l->stream);
			exit(1);
		}
	wr(dma, DMA_LIFCR, DMA_SFLAGS(l->stream));

	/* Fill the table first */
	seed(l, c, 0);

	wr(dma, DMA_SPAR(l->stream), l->tim_base + TIM_DMAR);
	wr(dma, DMA_SM0AR(l->stream), l->table_base);
	wr(dma, DMA_SNDTR(l->stream), 3 * STEPS);
	wr(dma, DMA_SFCR(l->stream), 0);
	wr(dma, DMA_SCR(l->stream), DMA_SCR_CFG);
	wr(dma, DMAMUX_CCR(l->mux), l->req);
	wr(l->tim, TIM_DCR, TIM_DCR_CCR1_3);
	wr(dma, DMA_SCR(l->stream), DMA_SCR_CFG | DMA_SCR_EN);
	wr(l->tim, TIM_DIER, rd(l->tim, TIM_DIER) | TIM_DIER_UDE);
}

/* Adopt a running stream, else start one (also after a DMA error clears EN) */
static void run(const struct led *l, const struct cmd *c)
{
	if (dma_running(l))
		seed(l, c, 1);
	else
		dma_start(l, c);
}

static volatile void *map(int fd, off_t base, size_t len)
{
	void *p = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, base);

	if (p == MAP_FAILED)
		die("mmap /dev/mem");
	return p;
}

static void handle(const struct led *l, const char *line)
{
	struct cmd c;

	if (parse_cmd(line, &c)) {
		fprintf(stderr, "led-dma: bad command on %s: %s\n", l->ctl, line);
		return;
	}
	run(l, &c);
}

/* One command FIFO, drained on demand */
struct mailbox {
	const struct led *led;
	int fd;
	size_t len;		/* bytes in acc */
	int drop;		/* line is overlong */
	char acc[1024], last[1024];
};

/* Close the pending line, keeping it in `last` if it is usable; 1 if kept */
static int capture(struct mailbox *m)
{
	int ok = m->len && !m->drop;

	if (ok) {
		memcpy(m->last, m->acc, m->len);
		m->last[m->len] = '\0';
	}
	m->len = 0;
	m->drop = 0;
	return ok;
}

/* Drain everything pending, act on the last line only */
static void mailbox_drain(struct mailbox *m)
{
	char chunk[512];
	ssize_t n, i;
	int got = 0;

	while ((n = read(m->fd, chunk, sizeof(chunk))) > 0)
		for (i = 0; i < n; i++) {
			if (chunk[i] == '\n') {
				got |= capture(m);
				continue;
			}
			/* Long lines are dropped, not truncated */
			if (m->len < sizeof(m->acc) - 1)
				m->acc[m->len++] = chunk[i];
			else
				m->drop = 1;
		}
	/* Writes up to PIPE_BUF are atomic. A leftover is a final line without \n. */
	got |= capture(m);
	if (got)
		handle(m->led, m->last);
}

/* Both mailboxes, served from one process */
static void serve(void)
{
	struct mailbox m[NLEDS];
	struct pollfd p[NLEDS];
	unsigned int i;

	if (mkdir(CTL_DIR, 0755) && errno != EEXIST)
		die(CTL_DIR);
	for (i = 0; i < NLEDS; i++) {
		const char *ctl = leds[i].ctl;

		m[i].led = &leds[i];
		m[i].len = 0;
		m[i].drop = 0;
		unlink(ctl);
		if (mkfifo(ctl, 0620))
			die(ctl);
		/* O_RDWR holds a writer open, poll then never sees a hangup */
		m[i].fd = open(ctl, O_RDWR | O_NONBLOCK);
		if (m[i].fd < 0)
			die(ctl);
		p[i].fd = m[i].fd;
		p[i].events = POLLIN;
	}

	for (;;) {
		if (poll(p, NLEDS, -1) < 0) {
			if (errno == EINTR)
				continue;
			die("poll");
		}
		for (i = 0; i < NLEDS; i++)
			if (p[i].revents & POLLIN)
				mailbox_drain(&m[i]);
	}
}

/* Host-side check: print the table for a command without touching hardware */
static int dump(const struct cmd *c)
{
	uint16_t *table = calloc(3 * STEPS, sizeof(*table));
	unsigned int i;

	if (!table)
		die("calloc");
	fill(c);
	emit(c, table, 0, 0, ARR);
	printf("# arr %u rep %u\n", ARR, rep_for(c, 0, ARR));
	for (i = 0; i < 3 * STEPS; i += 3)
		printf("%u %u %u\n", table[i + 2], table[i], table[i + 1]);
	return 0;
}

static void usage(void)
{
	fprintf(stderr,
		"usage: led-dma [-k TIM_HZ] [-e PCT] [-d] [COMMAND]\n"
		"  -k  timer kernel clock (default: debugfs, else %lu)\n"
		"  -e  ramp edges over PCT%% of the period (default: 2, 0 = hard edge)\n"
		"  -d  print the table (R G B per step) for COMMAND and exit\n"
		"COMMAND: off | solid|blink|blink2|blink3|hue COLOR [MS] [@EDGE%%]\n"
		"         seq MS:[SHAPE:]COLOR [...] [@EDGE%%]\n"
		"COLOR: #rgb or #rrggbb, e.g. blink #c8c8c8 7000 @40\n"
		"EDGE:  edge ramp in %% of the period (0-%d)\n"
		"Plays COMMAND on the status LED (else keeps its current state),\n"
		"then reads the same commands from " STATUS_CTL "\n"
		"and " ACCENT_CTL "\n",
		TIM_CLK_HZ, EDGE_MAX_PCT);
	exit(2);
}

int main(int argc, char **argv)
{
	const char *boot = NULL;
	struct cmd c;
	int opt, do_dump = 0, fd;
	unsigned int i;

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
	read_clk();
	if (do_dump)
		return dump(&c);

	fd = open("/dev/mem", O_RDWR | O_SYNC);
	if (fd < 0)
		die("/dev/mem");
	dma = map(fd, DMA2_BASE, 0x2000);
	rcc = map(fd, RCC_BASE, 0x1000);
	for (i = 0; i < NLEDS; i++) {
		leds[i].tim = map(fd, leds[i].tim_base, 0x1000);
		leds[i].table = map(fd, leds[i].table_base, TABLE_SIZE);
	}
	close(fd);

	wr(rcc, RCC_MP_APB2ENSETR, RCC_TIM1EN);
	/* DMAMUX1 may be runtime-suspended; clock it for the channel writes */
	wr(rcc, RCC_MP_AHB2ENSETR, RCC_DMA2EN | RCC_DMAMUX1EN);

	if (boot)
		run(&leds[0], &c);
	serve();
}
