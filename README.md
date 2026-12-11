# syncro-led

Deadband Labs Syncro has a few RGB LEDs. Ideally, they do something interesting. This is that!

`led-dma` is a small daemon that drives the Syncro's RGB LEDs using hardware timers through DMA.
Importantly, that means there is no kernel driver servicing updates, or CPU left spinning in a
loop writing PWM values. To do this, syncro-led sets up a pattern table, points DMA at the timer,
and lets PWM hardware churn through it automatically.

Syncro has independent LED groups, controlled as below:

| Group | LED | Timer | DMA2 stream | Commands |
|---|---|---|---|---|
| status | D12 | TIM1 CH1-3 (G, B, R) | 0 | `/run/led-dma/status` |
| accent | D16-D18 | TIM8 CH1-3(N) (G, B, R) | 1 | `/run/led-dma/accent` |

Before Linux boots, U-Boot's Device Tree is used to set up the initial PWM values for the main
status LED. The ensures that there's a lit LED from first power-up until Linux is ready to take over,
and makes sure there is no hitch or interruption as execution is handed from the bootloader to the kernel.

The accent LEDs are configured to stay completely dark in Hi-Z until they receive their first command.

The syncro-os device tree setup can be found in `overlay/board/dts/parent-{u-boot,linux}.dtsi`.

## Why not just use ledtrig-pattern?

The standard Linux approach is to write PWM values from userspace through sysfs, or use the
`ledtrig-pattern` kernel trigger. This approach is robust and works across many hardware platforms.
It's also limited to 8-bit brightness with 50 ms updates, which means dim colors look visibly steppy
and do not fade smoothly. It's meant for basic status indication, not RGB-goodness.

This daemon instead takes tricks from the standard bare-metal STM32 firmware approach:
DMA bursts reload the timer's compare registers on every update cycle. The STM32MP1 shares
much of its timer/DMA peripherals with the Cortex-M line, so the trick carries over nicely.
As another reference, [pi-blaster](https://github.com/sarfata/pi-blaster) proved the concept on
the Raspberry Pi on Linux through `/dev/mem`.

As a result, syncro-led provides 13-bit duty at 20 kHz, 1024 table steps per pattern period, and no CPU
usage while patterns are playing. Dim colors don't flicker and fades are smooth. The 1024 PWM periods as
selected quantizes to 51.2 ms which is appropriate for long status LED patterns.

The catch: timer, DMA, and DMAMUX as described have to be split carefully between U-Boot, the Linux kernel,
and this daemon. That ownership split is documented in [led-dma.c](led-dma.c).

This does have some trade-offs as written:

- **Requires root, /dev/mem, and CONFIG_STRICT_DEVMEM off.** The
  daemon accesses hardware registers directly. Clear device-tree
  ownership of the contended peripherals is a must (see `led-dma.c`).
- **The kernel can't drive this LED natively.** If you need the
  kernel to trigger LED patterns on its own (disk activity, panic
  indicator), a kernel LED trigger is required.

These limitations would be possible to overcome by writing a complete kernel driver instead of a daemon.

## Usage

To update the active pattern, write to `/run/led-dma/status` or `/run/led-dma/accent`.
Within one FIFO, the newest pending line is played and older requests get dropped.

Programs should open the FIFO with `O_WRONLY | O_NONBLOCK`, write one line, and close.
A return value of `ENXIO` means the daemon is down (or `ENOENT` once the unit is stopped).
`EAGAIN` means the buffer is full and the update was dropped.

```sh
echo off > /run/led-dma/status
echo 'solid #000040' > /run/led-dma/status
echo 'blink #c8c8c8 7000 @40' > /run/led-dma/status   # COLOR [period ms] [@edge %]
echo 'blink3 #ff4000 1200' > /run/led-dma/status
echo 'seq 2000:hue:#ff00ff 2000:hue:#00ffff' > /run/led-dma/status
echo 'solid #400000' > /run/led-dma/accent         # same for the accent leds!
```

Colors are HTML-like `#rgb` or `#rrggbb` (with `#` optional). Period defaults to 1000 ms if omitted.

At startup the daemon plays the command given as its argument (e.g. `led-dma 'solid #000040'`) on the
status LED. The last pattern keeps running even after the daemon exits, until cleared or the board resets.

Extra flags:

- `led-dma -d COMMAND` prints the pattern table without touching hardware.
- `-k TIM_HZ` overrides the timer kernel clock (read from debugfs by default; both timers share `timg2_ck`).
- `-e PCT` ramps square edges over `PCT`% of the period, default 2, 0 = hard edges (override with `@EDGE`).

Available patterns: `solid`, `blink`, `blink2`, `blink3`, `hue`.

A new pattern starts at the phase matching the LED's current brightness where possible. This avoids a flash
when switching from a solid pattern to a breathing pattern or from a dim solid to a gentle blink.

`seq MS:[SHAPE:]COLOR ...` plays each step's shape (default `solid`) for `MS` ms, once per step, always starting
from the first. Up to 32 steps. `seq` doesn't nest.

## Build

```sh
make CC=arm-buildroot-linux-gnueabihf-gcc   # see dbl-buildroot for buildroot SDK
make check
```
