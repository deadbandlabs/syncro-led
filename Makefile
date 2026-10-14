# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright 2026 Deadband Inc.

CFLAGS += -Wall -Wextra -O2
LDLIBS := -lm
HOSTCC ?= cc

all: led-dma

led-dma: led-dma.c
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $< $(LDLIBS)

# Host-side table check (no hardware): solid red fills R only at full duty,
# breath spans dark to near-full and starts dark when nothing is lit
check: led-dma.c
	$(HOSTCC) -Wall -Wextra -O2 -o led-dma-host $< -lm
	./led-dma-host -d 'solid 255 0 0' | awk 'NR == 1 { top = $$3 + 1; next } \
		$$1 != top || $$2 || $$3 { exit 1 } END { if (NR != 1025) exit 1 }'
	./led-dma-host -d 'breath 255 255 255 7000' | awk 'NR == 1 { top = $$3 + 1; next } \
		NR == 2 && $$1 { exit 1 } $$1 > max { max = $$1 } END { if (max < 0.99 * top) exit 1 }'
	! ./led-dma-host -d 'breath 256 0 0' 2>/dev/null
	@echo check OK

install: led-dma
	install -Dm755 led-dma $(DESTDIR)/usr/bin/led-dma
	install -Dm644 led-dma.service $(DESTDIR)/usr/lib/systemd/system/led-dma.service

clean:
	$(RM) led-dma led-dma-host

.PHONY: all check install clean
