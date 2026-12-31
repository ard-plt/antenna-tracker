# Wiring and bench bring-up

Pins come from `include/pins.h` and match the pin map in `HARDWARE.md`. Wire one stage at a
time and do that stage's test before moving on. **Every wiring change happens with the pack
switched off and USB unplugged.**

## 1. Wiring

### Power
```
3S pack ─ BMS ─ fuse 5 A ─ switch ─┬─ PAN  DRV8825 VMOT  ─┐ 100 µF right at VMOT/GND
                                    ├─ TILT DRV8825 VMOT  ─┘ (watch the polarity)
                                    ├─ buck IN  → buck OUT 5.0 V → ESP32 VIN
                                    └─ 100 kΩ ─┬─ 33 kΩ ─ GND
                                               └─ ESP32 GPIO 34
All grounds (pack −, both driver GNDs, buck −, ESP32 GND) meet at one star point by the drivers.
```

### DRV8825 (two of them, wired the same apart from STEP/DIR)

| DRV8825 pin | Goes to | Pan | Tilt |
|---|---|---|---|
| EN | shared enable line → ESP32 GPIO 13, **10 kΩ pull-up to 3.3 V** | 13 | 13 |
| M0 | GND | | |
| M1 | GND | | |
| M2 | 3.3 V (sets 1/16 microstepping) | | |
| RST + SLP | tied together → 3.3 V | | |
| STEP | ESP32 | GPIO 25 | GPIO 27 |
| DIR | ESP32 | GPIO 26 | GPIO 14 |
| VMOT / GND (next to it) | pack rail after the switch, plus the 100 µF cap | | |
| B2 B1 A1 A2 | motor coils (see below) | | |
| FLT | ESP32, optional (see "Driver fault wires") | GPIO 18 | GPIO 19 |
| GND (logic) | ESP32 GND | | |

Our modules (purple, labels on the underside) name the pins STP, VMOT, 1A/2A/1B/2B.
- **Coil A is 1A + 2A and coil B is 1B + 2B.** On the board, the two pins nearest FLT are
  one coil, and the two nearest GND/VMOT are the other.
- **There are two GND pins.** Pack − goes to the one next to VMOT, and ESP32 GND goes to the
  one next to FLT. They're connected on the board.
- **The labels are on the underside,** so left and right swap when the trimpot side faces up.

Wire colours vary on motors like the 17HS4401, so **find the coil pairs with a multimeter**:
two wires that read about 1.5–2 Ω belong to one coil. Put one pair on A1/A2 and the other
on B1/B2. If an axis turns the wrong way, swap the two wires of **one** coil (power off).
Or leave the wiring alone: `set pan_rev 1` / `set tilt_rev 1`, then `save` (only accepted at pan 0, tilt 0, or before `zero`).

### Driver fault wires (optional, no new parts)
One wire from each DRV8825 FLT pin to the ESP32: pan → GPIO 18, tilt → GPIO 19. Power off while wiring.
The pin only pulls low, and the ESP32 holds it at 3.3 V. Some modules pull FLT up themselves: with the wire
**not** on the ESP32 yet, measure FLT against GND. If it reads more than 3.3 V, do not connect it.
Then `set flt_wired 1` and `save`. `status` shows `STATUS drivers ... pan=ok tilt=ok`, and a fault switches the drivers off.

| What broke | Does FLT show it? |
|---|---|
| Too hot | yes, clears by itself when it cools |
| Short circuit / over current | yes, until the motor supply is switched off and on |
| Motor supply too low | usually; with no supply at all it can read ok |
| Dead coil or output, unplugged motor wire | **no**: the skipped-step test in the dashboard finds these |
| Skipped steps | **no**: skipped-step test, or the hall sensors |

### Hall sensors

| Sensor pin | Goes to |
|---|---|
| S / OUT | GPIO 32 (pan), GPIO 33 (tilt) |
| + / VCC | 3.3 V to start with (see the note) |
| − / GND | GND |

The firmware turns on the internal pull-up. The signal reads low when the magnet is there.

**Note: the A3144 is rated for 4.5 V and up.** Many modules still work on 3.3 V. If yours
doesn't switch reliably on 3.3 V:
- **Bare A3144 (open collector):** power it from 5 V. That's safe, because the output only
  pulls the line low, and the ESP32 pull-up holds it at 3.3 V.
- **KY-003-style module:** it may have its own pull-up to VCC. Power the module from 5 V
  **with S unconnected** and measure S with no magnet nearby.
  - If S reads about 5 V, don't connect it to the ESP32 (the ESP32 isn't 5 V tolerant).
    Remove the module's pull-up resistor, or keep it on 3.3 V.

### SiK tap (optional; USB is the default source)
SiK ground radio TX → ESP32 GPIO 16, plus a common GND. **Leave GPIO 17 unconnected.** The
tracker only listens.

## 2. Bring-up tests, in order

Commands go to the console with `pio device monitor -b 115200`.

### Stage A: before anything is plugged into the ESP32
- [ ] No short between the pack rail and GND (multimeter, switch on, nothing plugged in).
- [ ] Buck output set to **5.0 V** before connecting it to VIN.
- [ ] Divider midpoint reads pack voltage × 0.248 (12.0 V → about 2.98 V).

### Stage B: ESP32 only, on USB (no drivers fitted)
- [ ] Flash `esp32dev` (real hall sensors). The boot banner appears and `status` answers.
- [ ] `status` shows `bat=usb` (no pack).
- [ ] Hall: bring the magnet up to each sensor and watch the hall fields in `status` flip.
- [ ] Battery: connect the divider and switch the pack on.
  - Compare `bat=` with a multimeter on the pack.
  - `set vbat_cal <meter/shown>`, then `save`.

### Stage C: drivers fitted, motors **unplugged**
- [ ] ESP32 on USB first: SLP/RST take their 3.3 V from it, and a sleeping DRV8825 reads
      Vref = 0 V. Then switch the motor supply on, measure Vref between the trimpot and GND
      and set it to **0.40 V** (0.8 A). Do both drivers.
- [ ] `status` shows `en=0`, and GPIO 13 measures about 3.3 V (drivers disabled).

### Stage D: motors connected, magnets **not** mounted yet
Without the magnets, the drift check can't trip while `zero` is set at an arbitrary angle.
- [ ] Power off, plug in the motors, power on. Both shafts turn freely by hand (EN is off at
      boot).
- [ ] `zero`: the motors lock (holding torque) and `en=1`.
- [ ] `goto 10 10`: pan turns **clockwise seen from above** and tilt goes **up**. If either
      is wrong, `goto 0 0`, then `set pan_rev 1` or `set tilt_rev 1` and `save` (a gear pair reverses the motor).
- [ ] `goto 90 0`, then `goto 0 0`: the head turns a quarter turn and comes back to its mark.
      If 90° isn't 90°, `STEPS_PER_DEG` (gear ratio or microstep wiring) is off.
- [ ] `goto 135 22`, `goto 270 45`, then back the same way, ten times (from 0, `goto 270` alone takes the
      short way to -90). The pan mark lands in the same place every time (no lost steps).
  - Raise Vref in 0.05 V steps only if an axis stalls.
  - The DRV8825 should run warm, not too hot to touch.
- [ ] `stop`: the head stops. With the payload mounted, tilt holds at 45° for a minute.

- [ ] Dashboard, Tracker page > Skipped-step test, for pan and for tilt: first without the antennas, then with
      them. Press "Use ...°/s", then Save to flash. This replaces the guessed speeds and accelerations.

### Stage E: homing
- [ ] Mount the magnets. `home` runs and ends in IDLE.
- [ ] Jot down where pan zero ended up.
  - Rotate the head to true north (or your reference mark).
  - Read `pan=` from `status`, then use `set pan_hall_off` with that value.
  - Do the same for tilt against a spirit level, then `save`.
- [ ] Run `home` five times. The final position repeats to within about 0.2°.
- [ ] If homing heads away from the magnet first and takes the long way, flip
      `PAN/TILT_HOME_APPROACH_DIR` in `config.h`.

### Stage F: tracking on the bench
- [ ] Dashboard, Tracker page > Practice plane (or `python3 tools/sim_plane.py` through mavlink-router). The
      head follows the circle, and pan passes the magnet without a FAULT. Then close passes, overhead and lost signal.
      Restart the ESP32 before using a real aircraft when the page says the practice home is still in it.
- [ ] Pull the pack (or drop it below 9.6 V with a bench supply): FAULT, drivers off.

Record the values you measured (Vref, hall offsets, vbat_cal, any speed/accel changes) in a
field-test note, and the GUESS constants in `config.h` can then become real numbers.
