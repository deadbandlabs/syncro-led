# syncro-led

`led-dma`: hardware-timed patterns for the DBL Syncro RGB status LED on the
STM32MP135. TIM1 drives the LED; a circular DMA2 burst reloads its CCR1-3 on
every timer update. This means fades and breathing run with zero CPU and no IRQ.

The daemon sleeps on a FIFO and only rewrites the pattern table on a command.

Requires the syncro-os device tree setup in `overlay/board/dts/parent-{u-boot,linux}.dtsi`.

## Why not software patterns (ledtrig-pattern)?

Typically, the validated or suggested approach for LED control on Linux is to use
userspace write loops via kernel PWM through sysfs, as seen in ST reference material.

Alternatively, timer DMA bursts into Timer compare registers are a standard bare-metal
MCU approach, and the STM32MP1 shares many IO peripherals with STM32 Cortex MCUs.

Through Linux, userspace DMA is a well-supported approach (e.g.
[pi-blaster](https://github.com/sarfata/pi-blaster) on the Raspberry Pi) through `/dev/mem`.
However, on the STM32MP1 the timer, DMA and DMA mux must be split carefully between
U-Boot, the kernel and the daemon. That ownership is documented in the header comment
of [`led-dma.c`](led-dma.c).

As a side benefit, this approach provides improved resolution: 13-bit duty at 20 kHz,
with 1024 table steps per pattern period. This mainly avoids visible 8-bit stepping artifacts
at the dim end in `ledtrig-pattern` which is limited to 0-255 brightness and 50 ms updates.
Periods are quantised to 51.2 ms (1024 PWM periods).

And some particular trade-offs:

- **Requires root, /dev/mem, CONFIG_STRICT_DEVMEM off**, and clear device tree
  ownership of the contended peripherals (see `led-dma.c`).
- **The kernel can't drive this LED itself.** If the kernel must natively trigger LED
  patterns (disk activity, panic), a kernel LED trigger is likely the better fit.

## Usage

Write to `/run/led-dma/ctl`, the newest pending line wins.

Programs should open the FIFO with `O_WRONLY | O_NONBLOCK`, write one line, and
close: `ENXIO` means the daemon is down (`ENOENT` once the unit is stopped),
`EAGAIN` means the buffer is full and the hint is dropped.

```sh
echo off > /run/led-dma/ctl
echo 'solid #000040' > /run/led-dma/ctl
echo 'blink #c8c8c8 7000 @40' > /run/led-dma/ctl   # COLOR [period ms] [@edge %]
echo 'blink3 #ff4000 1200' > /run/led-dma/ctl
echo 'seq 2000:hue:#ff00ff 2000:hue:#00ffff' > /run/led-dma/ctl
```

Colors are `#rgb` or `#rrggbb` (`#` optional). The period defaults to 1000 ms if omitted.

At startup the daemon plays the command given as its argument (e.g.
`led-dma 'solid #000040'`), else keeps the current LED state. The last pattern keeps
running after the daemon exits, until it is cleared or the board resets.

`led-dma -d COMMAND` prints the table without touching hardware.
`-k TIM1_HZ` overrides the TIM1 kernel clock (read from debugfs by default).
`-e PCT` ramps square edges over `PCT`% of the period (default 2, 0 = hard edges);
a trailing `@EDGE` overrides it per command.

Available patterns: `solid`, `blink`, `blink2`, `blink3`, `hue`.
A new pattern starts at the phase matching the LED's current brightness, for smooth
transitions.

`seq MS:[SHAPE:]COLOR ...` plays each step's shape (default `solid`) for `MS` ms,
once per step, and always starts at the first step. Up to 32 steps; `seq` can't nest.

## Build

```sh
make CC=arm-buildroot-linux-gnueabihf-gcc   # cross
make check                                  # host-side table test
```
