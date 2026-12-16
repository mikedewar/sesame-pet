# LM2596 buck converter module

The servo-rail regulator for sesame-pet: steps the 7.4 V 2S Bambu Lab pack (14500 cells × 2) down to ~5 V to feed the PCA9685's V+ terminal.

## Spec

- **Chip:** TI LM2596-ADJ, 150 kHz step-down PWM switcher.
- **Input:** 4.5–40 V (practical: 5–35 V; derate above 30 V).
- **Output:** 1.23–37 V, adjustable via multi-turn trimpot.
- **Current:** 3 A continuous, 4.5 A peak (chip spec). **Clone modules rarely hit the datasheet number** — ~2 A continuous is a safer working assumption before heatsinking.
- **Switching frequency:** 150 kHz, ±15%.
- **Efficiency:** ~82–92% depending on ratio; higher step-down = lower efficiency.
- **Form factor:** 43 × 21 × 14 mm, 4 × M3 mounting holes on common clones.

## Why this one

The original Sesame firmware ran everything off USB 5 V; v2 moves to a battery pack and needs a regulator that:

- Accepts 7.4 V (2S 14500) comfortably.
- Delivers ~5 V at a few amps for 12 moving servos.
- Doesn't need a heatsink for the first bring-up.

LM2596 modules tick all three at £1–3 each. The alternative is the **Pi Hut DC-DC 7–24 V → 5 V 4 A buck** — a cleaner, pre-set 5 V module with better ripple, worth keeping as a drop-in replacement if a clone LM2596 misbehaves.

## Calibrate BEFORE connecting the load

**Burnt-chip insurance.** The trimpot often arrives set to max output (~35 V) from the factory. Connecting it to the PCA9685 or ESP32 without checking first will fry both.

Procedure:

1. Connect input to the 7.4 V pack (or a bench supply at 7.4 V).
2. Leave the OUT+ / OUT− terminals **open** — no load.
3. Meter across OUT+ / OUT−.
4. Turn the trimpot slowly — counter-clockwise lowers output on most clones (verify direction on yours; some are backwards).
5. Trim to **5.00 ± 0.05 V**.
6. Repeat the reading at the PCA9685 end of the wires once connected, under light load — long runs + crimped joints eat ~0.1 V.

The trimpot is a 25-turn pot on real Bourns parts; cheap clones use a 1-turn pot that's twitchy. Use a small flat screwdriver, not a cross-head — the slot is shallow.

## Clone reliability

**One module already popped on the bench.** Symptom: smoke, fried LM2596, blown input cap. Cause suspected:

- Input cap undersized / wrong voltage rating.
- Load spike beyond datasheet while powering a dying servo.

Standing practice for sesame-pet:

- **Buy 3, use 1, bench-test the other 2.** They're cheap enough.
- Prefer modules with a **visible heatsink mounting hole** (TO-263 package screwed to a copper pour or alu plate).
- If reliability becomes a theme, swap to the Pi Hut 7–24 V → 5 V 4 A module (fixed-output, no trimpot, better QC).

## Polarity

- Silkscreen on both ends is reliable on name-brand modules; **meter clones before plugging in.**
- Input polarity reversal usually kills the input cap and the chip's VIN pin in ~1 s.
- Output polarity reversal (if the clone has a protection diode, which most don't) blows the diode; otherwise damages the load.

## Ripple

- Typical ripple at 2 A: ~50 mV peak-to-peak with the stock 220 µF output cap.
- Servos don't care at 50 mV.
- If you're ever using the same rail to feed logic (avoid this on sesame-pet), add a second 100 µF + 100 nF close to the chip.

## UBEC trap

Switching regulators branded as "UBEC" (Universal Battery Eliminator Circuit) are sometimes drop-in alternatives — same role, cleaner marketing. But:

- Many sold as "8 A UBEC" are **rated for burst**; continuous is half or less.
- Matek SVPDB boards look like UBECs but the "8S / 12S" in the name refers to **cell count** (max input voltage), not channel count. Easy misread.
- Some UBECs output 6 V, not 5 V — bad for most servos' lifespan and immediately bad for the PCA9685's V+ pin if VCC is tied to 3.3 V (OK) or if the chip is on the edge of spec.

Stick with the LM2596 or Pi Hut module. Document the brand + output voltage in the project wiring doc whenever you swap.

## Thermal

- Under ~2 A, no heatsink needed at room temp.
- Above ~2 A continuous: either bolt a small heatsink to the LM2596's tab, or use the Pi Hut 4 A module.
- Inside the sesame enclosure (still air, next to a Pi and 12 servos) things will run 10–15 °C hotter than open bench — don't trust bench thermals.

## References

- Full wiring topology: [`../wiring.md`](../wiring.md)
- PCA9685 load side: [`pca9685-servo-board.md`](pca9685-servo-board.md)
