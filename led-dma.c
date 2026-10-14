// SPDX-License-Identifier: GPL-2.0-or-later
// Copyright 2026 Deadband Inc.
/*
 * led-dma: hardware-timed patterns for the Syncro RGB status LED
 *
 * TIM1 CH1-3 drive the LED as G, B, R. The LED is common anode, so the PWM
 * outputs are inverted. On every TIM1 update event, a DMA2 burst copies the
 * next {CCR1, CCR2, CCR3} entry of a circular table into the timer. This
 * means patterns run with no CPU, IRQ or kernel driver involvement, and this
 * process only rewrites the table and the repetition counter (step rate)
 * when a command arrives. The last pattern keeps running after exit until it
 * is explicitly cleared or the board resets.
 *
 * Peripheral ownership is split between U-Boot, the kernel and this process,
 * see overlay/board/dts/parent-{u-boot,linux}.dtsi:
 *
 *  - TIM1: U-Boot starts the PWM via pwm-leds (dim white) and leaves it
 *    running. Linux has no LED device and never touches TIM1 or its pin mux.
 *    Therefore, the boot status is held until the first pattern starts.
 *
 *    pwm-stm32 must still stay bound, with no consumers. The stm32-timers
 *    MFD regmap enables TIM1_K around each register access and gates it
 *    after, and only the pwm probe holds a clock ref (one per channel U-Boot
 *    left enabled). The pwm node must not have pinctrl: pinctrl probes late
 *    (~1 s, after OP-TEE) and the device link defers pwm for that long,
 *    which freezes TIM1 and shows as a ~150 ms blip at kernel start.
 *
 *    As a result, writes through /sys/class/pwm will clobber TIM1, and the
 *    pwm-stm32 suspend hook returns -EBUSY with channels on (syncro has
 *    SUSPEND=n).
 *
 *  - DMA2: disabled in the kernel DT. This process enables its clock in RCC.
 *
 *  - DMAMUX1: owned by the kernel for other peripherals, but with DMA1 as its
 *    only dma-master. stm32-dmamux then only allocates channels 0-7 (ch N
 *    feeds DMA1 stream N) and skips the mux reset. We use ch8, which feeds
 *    DMA2 stream 0.
 *
 *    Runtime PM gates the DMAMUX1 clock while idle. Clearing DMAMUX1EN with
 *    a pattern running showed routed requests keep flowing, so this can't
 *    freeze the LED. The clock is only needed for the C8CR write at setup.
 *
 *  - Table: stored in the led_dma reserved-memory region at BUF_BASE. The
 *    region is no-map, so it sits outside System RAM and /dev/mem maps it
 *    uncached. This means DMA always sees the latest CPU writes.
 *
 * Commands are read one per line from CTL_PATH, where the newest wins and
 * older pending lines are dropped:
 *
 *   off
 *   SHAPE R G B [PERIOD_MS]      SHAPE: solid, breath, pulse, blink
 *
 * R G B set each channel's peak duty (0-255). Gamma is applied to the
 * shape's brightness curve, not the color.
 */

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

/* include/linux/mfd/stm32-timers.h */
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
#define TIM_CCMR_PWM1	((1u << 3) | (6u << 4))	/* OCxPE + PWM mode 1 */
#define TIM_CCER_INV(n)	(3u << (4 * (n)))	/* CCxE + CCxP: active low */
#define TIM_BDTR_MOE	(1u << 15)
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
#define PWM_HZ		20000	/* only used if U-Boot left TIM1 stopped */
#define TIM1_CLK_HZ	208900000ul	/* tim1_k with the syncro clock tree */
#define CTL_DIR		"/run/led-dma"
#define CTL_PATH	CTL_DIR "/ctl"

_Static_assert(STEPS * 3 * 4 <= BUF_SIZE, "pattern table is larger than BUF_SIZE");

enum shape { SOLID, BREATH, PULSE, BLINK };
static const char *const shape_names[] = { "solid", "breath", "pulse", "blink" };

struct cmd {
	enum shape shape;
	unsigned int rgb[3];
	unsigned int period_ms;
};

static volatile uint32_t *tim, *dma, *rcc;
static volatile void *table;
static int wide;		/* 32-bit table entries instead of 16-bit */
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

static double smooth(double x)
{
	return x * x * (3 - 2 * x);
}

/* Perceived level 0-1 at phase t in [0, 1) */
static double level(enum shape s, double t)
{
	switch (s) {
	case BREATH:
		/* 2/7 in, 2/7 out, 3/7 dark: the old led-breathe 2 s + 2 s + 3 s */
		if (t < 2 / 7.0)
			return smooth(t * 3.5);
		if (t < 4 / 7.0)
			return smooth((4 / 7.0 - t) * 3.5);
		return 0;
	case PULSE:
		return t < 0.1 ? smooth(t * 10) : smooth((1 - t) / 0.9);
	case BLINK:
		return t < 0.5;
	case SOLID:
	default:
		return 1;
	}
}

static int parse_cmd(const char *line, struct cmd *c)
{
	char shape[16], extra;
	unsigned int i;
	int n;

	memset(c, 0, sizeof(*c));
	c->period_ms = 1000;
	if (sscanf(line, "%15s", shape) != 1)
		return -1;
	if (!strcmp(shape, "off"))
		return sscanf(line, "%*s %c", &extra) == 1 ? -1 : 0;

	for (i = 0; i < sizeof(shape_names) / sizeof(*shape_names); i++)
		if (!strcmp(shape, shape_names[i]))
			break;
	if (i == sizeof(shape_names) / sizeof(*shape_names))
		return -1;
	c->shape = i;

	n = sscanf(line, "%*s %u %u %u %u %c", &c->rgb[0], &c->rgb[1],
		   &c->rgb[2], &c->period_ms, &extra);
	if (n != 3 && n != 4)
		return -1;
	if (c->period_ms < 1 || c->period_ms > 3600000)
		return -1;
	for (i = 0; i < 3; i++)
		if (c->rgb[i] > 255)
			return -1;
	return 0;
}

static void put(unsigned int i, uint32_t val)
{
	if (wide)
		((volatile uint32_t *)table)[i] = val;
	else
		((volatile uint16_t *)table)[i] = val > 0xffff ? 0xffff : val;
}

/*
 * Write the pattern into the table so entry `start` (the next one DMA reads)
 * plays the phase whose brightness is closest to `cur` (0-1 duty of the
 * brightest channel now). Writing forward from `start` stays ahead of the DMA
 * (one entry per step, milliseconds apart), so the switch is a single clean
 * jump at `start`, and the phase match makes that jump small.
 */
static void build(const struct cmd *c, uint32_t arr, unsigned int start, double cur)
{
	/* Channel order in the burst: CCR1 = G, CCR2 = B, CCR3 = R */
	static const int ch_rgb[3] = { 1, 2, 0 };
	static double duty[STEPS];
	unsigned int i, k, best = 0, peak = 0;
	double err, best_err = 2;

	for (i = 0; i < 3; i++)
		if (c->rgb[i] > peak)
			peak = c->rgb[i];

	for (i = 0; i < STEPS; i++) {
		duty[i] = pow(level(c->shape, (double)i / STEPS), GAMMA);
		err = fabs(duty[i] * peak / 255 - cur);
		if (err < best_err) {
			best_err = err;
			best = i;
		}
	}

	for (k = 0; k < STEPS; k++) {
		unsigned int e = (start + k) % STEPS;
		double d = duty[(best + k) % STEPS];

		for (i = 0; i < 3; i++)
			put(e * 3 + i, lround(d * c->rgb[ch_rgb[i]] / 255 * (arr + 1)));
	}
	__sync_synchronize();
}

/* Repetition count so STEPS updates span the pattern period */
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

	return (done % (3 * STEPS) / 3 + 1) % STEPS;
}

static void apply(const struct cmd *c, unsigned int start)
{
	build(c, rd(tim, TIM_ARR), start, current_level());
	/* RCR is preloaded: the new step rate starts at the next update */
	wr(tim, TIM_RCR, rep_for(c, rd(tim, TIM_PSC), rd(tim, TIM_ARR)));
}

/*
 * Normally U-Boot left the PWM running; otherwise start it dark
 * Pins are only muxed by U-Boot, this path assumes pwm-leds setup is complete
 */
static void tim_start_if_stopped(void)
{
	uint32_t total, psc;
	unsigned int i;

	if ((rd(tim, TIM_CR1) & TIM_CR1_CEN) && rd(tim, TIM_ARR))
		return;

	total = tim_clk / PWM_HZ;
	psc = (total - 1) / 65536;
	wr(tim, TIM_CR1, TIM_CR1_ARPE);
	wr(tim, TIM_PSC, psc);
	wr(tim, TIM_ARR, total / (psc + 1) - 1);
	for (i = 0; i < 3; i++)
		wr(tim, TIM_CCR1 + 4 * i, 0);
	wr(tim, TIM_CCMR1, TIM_CCMR_PWM1 | TIM_CCMR_PWM1 << 8);
	wr(tim, TIM_CCMR2, TIM_CCMR_PWM1);
	wr(tim, TIM_CCER, TIM_CCER_INV(0) | TIM_CCER_INV(1) | TIM_CCER_INV(2));
	wr(tim, TIM_BDTR, rd(tim, TIM_BDTR) | TIM_BDTR_MOE);
	wr(tim, TIM_EGR, TIM_EGR_UG);
	wr(tim, TIM_CR1, TIM_CR1_ARPE | TIM_CR1_CEN);
	fprintf(stderr, "led-dma: TIM1 was stopped, started at %d Hz\n", PWM_HZ);
}

static uint32_t scr_cfg(void)
{
	return DMA_SCR_M2P | DMA_SCR_CIRC | DMA_SCR_MINC |
	       DMA_SCR_SIZE(wide ? 2u : 1u) | DMA_SCR_PL_HIGH;
}

/* A previous instance's stream: keep it running and just rewrite the table */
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

	tim_start_if_stopped();

	wr(tim, TIM_DIER, rd(tim, TIM_DIER) & ~TIM_DIER_UDE);
	wr(dma, DMA_S0CR, 0);
	for (i = 0; rd(dma, DMA_S0CR) & DMA_SCR_EN; i++)
		if (i > 1000000) {
			fprintf(stderr, "led-dma: DMA2 stream 0 won't stop\n");
			exit(1);
		}
	wr(dma, DMA_LIFCR, DMA_S0_FLAGS);

	/* Table first: the first burst seeds from entry 0 */
	apply(c, 0);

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

static volatile uint32_t *map(int fd, off_t base, size_t len)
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
	apply(&c, next_entry());
}

/* Mailbox FIFO: drain everything pending, act on the last line only */
static void serve(void)
{
	char chunk[512], acc[128], last[128];
	size_t len = 0;
	ssize_t n, i;
	int fd, got;

	if (mkdir(CTL_DIR, 0755) && errno != EEXIST)
		die(CTL_DIR);
	unlink(CTL_PATH);
	if (mkfifo(CTL_PATH, 0620))
		die(CTL_PATH);
	/* O_RDWR keeps a writer open, so poll never sees a hangup */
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
		while ((n = read(fd, chunk, sizeof(chunk))) > 0) {
			for (i = 0; i < n; i++) {
				if (chunk[i] != '\n') {
					/* Overlong lines truncate and then fail to parse */
					if (len < sizeof(acc) - 1)
						acc[len++] = chunk[i];
					continue;
				}
				if (len) {
					memcpy(last, acc, len);
					last[len] = '\0';
					got = 1;
				}
				len = 0;
			}
		}
		/* Writes up to PIPE_BUF are atomic: a leftover is a final line without \n */
		if (len) {
			memcpy(last, acc, len);
			last[len] = '\0';
			got = 1;
			len = 0;
		}
		if (got)
			handle(last);
	}
}

/* Host-side check: print the table for a command without touching hardware */
static int dump(const struct cmd *c)
{
	uint32_t total = tim_clk / PWM_HZ, psc = (total - 1) / 65536;
	uint32_t arr = total / (psc + 1) - 1;
	unsigned int i;

	table = calloc(3 * STEPS, sizeof(uint32_t));
	if (!table)
		die("calloc");
	wide = 1;
	build(c, arr, 0, 0);
	printf("# arr %u rep %u\n", arr, rep_for(c, psc, arr));
	for (i = 0; i < 3 * STEPS; i += 3)
		printf("%u %u %u\n", ((uint32_t *)table)[i + 2],
		       ((uint32_t *)table)[i], ((uint32_t *)table)[i + 1]);
	return 0;
}

static void usage(void)
{
	fprintf(stderr,
		"usage: led-dma [-w] [-k TIM1_HZ] [-d] [COMMAND]\n"
		"  -w  32-bit DMA transfers (default 16-bit)\n"
		"  -k  TIM1 kernel clock (default: debugfs, else %lu)\n"
		"  -d  print the table (R G B per step) for COMMAND and exit\n"
		"COMMAND: off | solid|breath|pulse|blink R G B [MS]\n"
		"then reads the same commands from " CTL_PATH "\n",
		TIM1_CLK_HZ);
	exit(2);
}

int main(int argc, char **argv)
{
	const char *boot = "breath 200 200 200 7000";
	struct cmd c;
	int opt, do_dump = 0, fd;

	while ((opt = getopt(argc, argv, "wk:d")) != -1) {
		switch (opt) {
		case 'w':
			wide = 1;
			break;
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
	if (parse_cmd(boot, &c)) {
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

	if (dma_running())
		apply(&c, next_entry());
	else
		dma_start(&c);

	serve();
}
