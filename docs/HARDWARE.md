# Hardware — electronics (budget build)

Mechanics (frame, bearings, gears, cable wrap) are in the separate mechanical brief.
This file is the source of truth for electronics. Keep it in sync with `include/pins.h`.
Step-by-step wiring and bench bring-up: `BRINGUP.md`.
Goal: lowest cost that still tracks reliably. No optional parts.

## Bill of materials

| # | Part | Qty | Notes |
|---|---|---|---|
| 1 | ESP32 DevKit V1 (ESP32-WROOM-32, 30 or 38 pin, CP2102/CH340 USB) | 1 | Cheapest ESP32 board. A spare ESP32-S3 also works (see bottom) |
| 2 | NEMA 17 stepper, 1.8°, ≥0.4 Nm, ≤1.5 A/phase (e.g. 17HS4401) | 2 | Pan + tilt, through 5:1 gears (17-tooth pinion, 85-tooth gear, module 1.25) |
| 3 | **DRV8825** step driver module (+ small heatsink) | 2 | 1.5 A/phase, 1/32 microstep, 8.2–45 V. Current set with trimpot |
| 4 | Hall sensor module A3144 (or KY-003) + small neodymium magnet | 2 | Homing, one per axis |
| 5 | Buck converter, 5 V ≥1 A (MP1584 / LM2596 module) | 1 | Feeds ESP32 VIN |
| 6 | 3S2P 18650 Li-ion pack (6 cells) + 3S BMS (≥10 A, balancing) | 1 | 9.0–12.6 V. Motor rail straight from pack |
| 7 | 12.6 V Li-ion charger (3S, CC/CV) | 1 | Charge pack through BMS. Skip if you already have one |
| 8 | Fuse 5 A + holder, toggle switch | 1 | Protection |
| 9 | Electrolytic cap 100 µF / 25 V (or higher V) | 2 | One at each DRV8825 VMOT, **mandatory** |
| 10 | Resistors 100 kΩ + 33 kΩ | 1 set | Battery voltage divider |
| 11 | 10 kΩ resistor | 1 | Pull-up on shared EN (drivers disabled at boot) |
| 12 | Perfboard, pin headers, JST-XH connectors, wire | — | |

### What was removed and why
- **AS5600 magnetic encoders — not needed.** With correct driver current, 5:1 gears and a
  balanced head, steppers don't lose steps. Firmware re-checks position every time the pan
  passes the hall sensor, which catches drift for free.
- **TMC2209 — not stocked in Turkish shops.** DRV8825 is pin compatible, available, cheap.
  Downsides: louder (irrelevant at an airfield) and current is set by trimpot, not software.
  Cheapest fallback: **A4988** (same pinout, 1/16 microstep, ~1 A without cooling).
- **OLED, buttons, buzzer, GPS, compass, SBC power** — removed. Status and commands go over USB
  serial from the laptop, which is at the ground station anyway. Tracker position comes from
  the aircraft's HOME_POSITION.
- **LiPo** — replaced by an 18650 Li-ion pack. Total draw is ~1–2 A, Li-ion handles it easily.

### Do the hall sensors have to be there?
Strictly no — firmware supports **manual zero** (point the head at the north mark and level,
then send `zero` over serial). But without them a missed step goes unnoticed until the link
drops. Two hall modules + magnets cost very little, so they are in the build.

## Position source

1. **Default: USB serial from the laptop.** `mavlink-router` takes the SiK 868 MHz radio and
   sends a copy to the ESP32 over the DevKit's USB port. Same cable powers logic during bench work.
2. **Laptop-independent option (just wires):** ESP32 UART2 RX listens to the SiK ground radio's
   TTL TX line (listen-only, never drive its RX).

SiK 868 MHz is independent from the 5.8 GHz wfb-ng link, so the tracker keeps getting positions
even when the video link it steers is down.

## Pin map (ESP32 DevKit V1)

| Function | GPIO | Notes |
|---|---|---|
| PAN STEP / DIR | 25 / 26 | |
| TILT STEP / DIR | 27 / 14 | |
| Drivers ENABLE (shared, active low) | 13 | 10 kΩ pull-up to 3.3 V → disabled at boot |
| Hall PAN / TILT | 32 / 33 | INPUT_PULLUP, active low |
| Driver fault (FLT) PAN / TILT | 18 / 19 | Optional, two wires. INPUT_PULLUP, active low. Then `set flt_wired 1`, `save` |
| MAVLink UART2 RX / TX | 16 / 17 | TAP mode: only RX connected |
| Battery voltage (ADC1) | 34 | Divider 100 k (top) / 33 k (bottom): 12.6 V → 3.13 V |
| Status LED | 2 | Onboard LED |
| USB serial (MAVLink in + console) | 1 / 3 | UART0 via USB bridge |

Avoid: 0, 2 as input, 5, 12, 15 (strapping), 6–11 (flash). 34–39 are input-only, no pull-ups.

### DRV8825 wiring (each)
- VMOT/GND → battery rail (after fuse), **100 µF cap right at the pins**.
- STEP/DIR → pins above. ENABLE → shared GPIO 13. RESET + SLEEP tied together to 3.3 V.
- M0, M1, M2 → **hard-wired for 1/16**: M0=GND, M1=GND, M2=3.3 V. (1/32 = all three high.)
- FAULT (FLT) → GPIO 18 (pan) / 19 (tilt), optional. Open drain: low = too hot, short circuit or supply too
  low. It does not show a dead coil, an unplugged motor or skipped steps. Logic GND common with ESP32.
- **Current limit:** Vref = I_limit / 2. For 1.0 A → Vref 0.50 V. Start at ~0.8 A (Vref 0.40 V),
  raise only if the axis stalls. Set it with motor unplugged, VMOT powered.

## Power

```
3S2P Li-ion ─ BMS ─ fuse 5 A ─ switch ─┬─ DRV8825 PAN VMOT  (+100 µF)
                                       ├─ DRV8825 TILT VMOT (+100 µF)
                                       ├─ 5 V buck ─ ESP32 VIN
                                       └─ divider 100k/33k ─ GPIO 34
Common ground star point near the drivers.
```
- Never plug/unplug a motor while VMOT is powered (kills the driver).
- Low-battery cutoff in firmware at 9.6 V (3.2 V/cell) → disable motors, warn over serial.
  The BMS is the hard backup.
- Buy known-brand 18650 cells (Samsung/LG/Molicel), all the same model and charge level.

## Motion numbers (from mechanical brief)

- Pan: ±270° with cable wrap, target 60–90 °/s. Tilt: 0–90°, target 30–45 °/s.
- 1/16 microstep, 5:1 gears (85/17 teeth, both axes): 200 × 16 × 5 = 16 000 steps per output rev = 0.0225°/step.
- Gear play is not seen or corrected: about 0.3° at the antenna at the 63.75 mm centre distance, more if the pinion is loose on its shaft.
- 90 °/s pan = 4 000 steps/s — easy for FastAccelStepper on ESP32.
- Pointing target ±2°.

## Using an ESP32-S3 instead
Works the same with FastAccelStepper. Use `env:esp32s3` in platformio.ini and these pins:
PAN 4/5, TILT 6/7, EN 15, HALL 12/13, FLT 10/11, UART1 RX 39, VBAT GPIO 1. Native USB is the console.
