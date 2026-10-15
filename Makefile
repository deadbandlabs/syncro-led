# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright 2026 Deadband Inc.

CFLAGS += -Wall -Wextra -O2
LDLIBS := -lm
HOSTCC ?= cc

all: led-dma

led-dma: led-dma.c
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $< $(LDLIBS)

# Host-side table check
check: led-dma.c
	$(HOSTCC) -Wall -Wextra -O2 -o led-dma-host $< -lm
# solid: '#' optional, linear duty
	./led-dma-host -d 'solid c8c8c8' | awk 'NR == 1 { top = $$3 + 1; next } \
		$$1 < 0.78 * top || $$1 > 0.80 * top || $$1 != $$2 || $$2 != $$3 { exit 1 }'
# seq: 1 s lit in 11 s, hard edges, no gamma
	./led-dma-host -d 'seq 1000:#800000 10000:#000000 @0' | awk 'NR == 1 { top = $$3 + 1; next } \
		{ n++; if ($$1 > 0) { lit++; if ($$1 < 0.98 * top * 128 / 255 || \
		  $$1 > 1.02 * top * 128 / 255) bad++ } } \
		END { if (lit != 94 || bad || n != 1024) exit 1 }'
# seq shapes: red<->blue, then blue<->green
	./led-dma-host -d 'seq 2000:hue:#ff00ff 2000:hue:#00ffff' | \
		awk 'NR>1{n++; if(n<=512){r1+=$$1;g1+=$$2}else{r2+=$$1;b2+=$$3}} \
		END{if(r2>0.05*r1||g1>0.05*b2)exit 1}'
# @EDGE: no step exceeds the slew limit, still peaks
	./led-dma-host -d 'blink #c8c8c8 7000 @40' | awk 'NR == 1 { top = $$3 + 1; next } \
		{ v[++n] = $$1; if ($$1 > p) p = $$1 } \
		END { if (p < 0.78 * top) exit 1; md = 1.05 * top / (0.40 * 1024); \
		for (i = 1; i <= n; i++) { d = v[i] - v[i % n + 1]; if (d < 0) d = -d; \
		if (d > md) exit 1 } }'
# rep: clamps at 0, scales with the period
	./led-dma-host -d 'blink #ffffff 1' | awk 'NR == 1 { exit $$NF != 0 }'
	./led-dma-host -d 'blink #ffffff 7000' | awk 'NR == 1 { exit $$NF < 100 }'
# rejected commands
	@for c in 'blink #gg0000' 'blink #f00ff' 'blink #ff0000 0' 'blink #f00 7000 @60' \
		  'blink #f00 7000 @5 @5' 'blink #f00 @40 7000' 'blink9 #f00' 'chase #fff' \
		  'seq' 'seq 0:#123456' 'seq 500:seq:#ff0000' 'seq 500:#ffffff @0 junk' \
		  'seq 3600001:#123456'; do \
		if ./led-dma-host -d "$$c" >/dev/null 2>&1; then \
			echo "accepted bad: $$c"; exit 1; \
		fi; \
	done
	@echo check OK

install: led-dma
	install -Dm755 led-dma $(DESTDIR)/usr/bin/led-dma
	install -Dm644 led-dma.service $(DESTDIR)/usr/lib/systemd/system/led-dma.service

clean:
	$(RM) led-dma led-dma-host

.PHONY: all check install clean
