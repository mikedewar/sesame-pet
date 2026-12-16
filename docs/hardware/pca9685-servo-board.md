# PCA9685 16-channel I²C servo driver

The servo brain for sesame-pet. An NXP PCA9685 on a breakout board that turns the ESP32's two-wire I²C bus into 16 independent PWM channels — one per servo.

## Why it's here

The original Sesame firmware spoke directly to PCA9685 from the ESP32-S2 Mini via Adafruit's Arduino driver. For v2 that port carries over unchanged: the ESP32-S3-CAM-OV5640 shares the same I²C bus with the on-board camera + IO expander (GPIO 7 SDA / 8 SCL), and the PCA9685 sits at address `0x40` alongside them.

Running servos from GPIOs directly on the ESP32-S3 is a dead end:

- Not enough free GPIOs (the DVP camera eats 12 of them).
- The S3's LEDC peripheral can do 8 channels, 16 is marginal.
- Single-rail PWM with shared ground causes camera glitching (the servo current spikes cross-couple into XCLK/PCLK).

PCA9685 moves PWM generation off-chip and lets us give the servos their own power rail.

## Chip basics

- **16 PWM channels, 12-bit resolution per channel** — 0–4095 ticks per period.
- **One frequency for the whole chip.** Set to 50 Hz for standard RC servos (20 ms period). All 16 channels share this.
- **Independent on/off edges per channel** — not just duty cycle; useful if you ever want to stagger channels to reduce peak current, which Adafruit's driver doesn't expose by default.
- **I²C, address `0x40`** by default. Six solder jumpers let you move it (A0–A5) if you ever stack boards, but with one board it's always `0x40`.
- **Open-drain OE pin** — tie low (or leave floating; on-board pulldown) to enable outputs. Pulling high disables all 16 channels in one move — useful kill-switch wire if you ever add one.

## Two separate supplies

The breakout has **two power pins** and this trips everyone up at least once:

| Pin  | Purpose                              | sesame-pet value |
|------|--------------------------------------|------------------|
| VCC  | Logic supply for the PCA9685 chip    | 3.3 V from the ESP32 board |
| V+   | Servo rail; feeds the output headers | ~5 V from the LM2596 buck, off the 7.4 V pack |

**Never bridge VCC and V+.** V+ carries servo current spikes (amps, inductive) and will ride up when a servo loads; feeding that into the chip's 3.3 V logic line reliably kills the chip.

**Common ground is mandatory.** The ESP32 GND, the PCA9685 GND, the LM2596 OUT−, and the servo pack NEG all have to meet. Floating grounds give you nondeterministic servo chatter and stressed I²C signalling.

## Reservoir cap

**One of 1000–2200 µF across V+/GND, right on the breakout.** The screw-terminal position is deliberately next to a pair of thru-holes for exactly this. Rationale:

- Servos pull 500 mA–1 A each when they wake up or hit the end-stop.
- 12 moving at once can brown out the LM2596 output faster than its feedback loop responds.
- A big cap near the PCA9685's V+ pin soaks the initial surge.

Polarity matters — electrolytic. Negative stripe to GND.

## Driving it from ESP-IDF

Two ways people have done this on ESP32 historically:

1. **Adafruit PCA9685 Arduino driver** — what the Sesame baseline uses. Pulls in `Wire.h`. Runs fine under the Arduino-as-component build.
2. **Native ESP-IDF I²C driver** — talk to the chip's registers directly. More ceremony, but keeps the project pure IDF.

For sesame-pet the current plan (from `sesame-robot-fork`) is to port the Arduino code to native IDF so we don't carry Arduino-as-component forever. The register map is small:

- `MODE1` (0x00) — sleep bit, auto-increment bit.
- `MODE2` (0x01) — invert, totem-pole/open-drain, output change on ACK/STOP.
- `PRESCALE` (0xFE) — frequency. For 50 Hz with the internal 25 MHz oscillator: `prescale = round(25e6 / (4096 * 50)) - 1 = 121` (0x79). **Must set the SLEEP bit before writing PRESCALE and clear it afterwards.**
- `LED0_ON_L` (0x06) onwards — four bytes per channel: ON_L, ON_H, OFF_L, OFF_H.

With MODE1 auto-increment on, you can burst-write all 64 bytes for all 16 channels in one transfer.

## Servo pulse widths

RC servos expect a 1–2 ms positive pulse every 20 ms. At 12-bit / 50 Hz:

- 1 period = 4096 ticks = 20 ms → 1 tick ≈ 4.88 µs
- 1 ms pulse = 205 ticks (typical "minimum" position)
- 1.5 ms pulse = 307 ticks (centre)
- 2 ms pulse = 410 ticks (typical "maximum" position)

Sesame's working range in the existing firmware is about **150–600 ticks** (≈ 732–2929 µs), i.e. the servo horns travel wider than the nominal 1–2 ms spec allows. Standard behaviour on most hobby servos but **check each servo's datasheet for stall before pinning the endpoints**, or you'll burn coils.

Centre it with an explicit `setPWM(ch, 0, 375)` before power-up so the horn doesn't snap to whatever ticks the chip comes up with.

## Known gotchas (carried from sesame-robot-control)

- **"Servos jitter when idle"** — usually a weak V+ supply (cheap LM2596 clones with no cap) or a floating ground. The reservoir cap + a good buck fixes it. Jitter in one channel only usually means the servo itself is dying.
- **"Channel 15 or 0 behaves weirdly"** — the Adafruit driver defaults channel 15 as "all call" if you don't disable it in MODE1. Either leave channel 15 unconnected, or clear ALLCALL in MODE1.
- **"I²C hangs after a brownout"** — the PCA9685 can lock its SDA line low if V+ drops while it's clocking out an edge. A bus-reset (nine high clock pulses with SDA released, then STOP) unsticks it; or just power-cycle the whole rig.
- **"Servos work on bench, buzz on robot"** — classic ground-loop. Check the 7.4 V pack GND is bonded to the 3.3 V logic GND at exactly one star point, not two.

## Rating

- Each servo output is rated **10 mA source / 25 mA sink** — fine, it's driving a gate not the motor.
- V+ terminal is rated to 8 A on the Adafruit breakout and most clones; beyond that your weakest link is the screw terminal and PCB trace.
- 12 micro-servos (SG90-class) drawing ~500 mA steady is ~6 A — within spec but close enough that fat V+ wire pays for itself.

## References

- Full wiring topology: [`../wiring.md`](../wiring.md)
- Buck details: [`lm2596-buck.md`](lm2596-buck.md)
- Camera build history (why PWM moved off-chip): [`../camera-build-history.md`](../camera-build-history.md)
