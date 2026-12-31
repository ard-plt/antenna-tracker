# Using the tracker: tools, console, settings

Start with `../README.md`. Wiring and first start-up are in `BRINGUP.md`. Run all commands from the repo folder.

## Build and host tools

```bash
pio test -e native          # 91 host unit tests (math, telemetry, motion, settings, battery, app)
pio run  -e esp32dev        # firmware (real hall sensors on GPIO 32/33)
pio run  -e esp32dev_sim    # same firmware, simulated hall sensors: runs on a bare board
pio run  -e native          # host tools (run again after `pio test`, which overwrites the binary), then:
.pio/build/native/program calc 40.0 30.0 100 39.9 29.85 400     # one-shot az/el
python3 tools/sim_plane.py --scenario circle --out - | .pio/build/native/program feed
                            # firmware telemetry path on the PC, no board needed
```

## With the board

```bash
# 1. fake plane straight into the ESP32, prints the tracker's TRK/ST lines
python3 tools/sim_plane.py --scenario circle --out /dev/ttyUSB0
# 2. real telemetry: mavlink-router -> UDP 14570 -> tracker_console.py -> ESP32
#    (router config: tools/mavlink-router.tracker-udp.conf)
python3 tools/tracker_console.py --serial /dev/ttyUSB0 --udp-port 14570
```

## Watch it

```bash
python3 tools/sim_plane.py --scenario circle --out - 2>/dev/null \
    | .pio/build/native/program feed 200 | python3 tools/tracker_view.py   # fake plane
tools/sitl_demo.sh      # ArduPlane SITL + mavlink-router; fly it from QGroundControl
```
`tracker_view.py` draws a top-down map (where the pan axis points) and a tilt side view. It also
works on the real tracker: `tracker_console.py ... | python3 tools/tracker_view.py`.

Tracker output: `TRK az=.. el=.. d=.. age=<fix age ms> src=<home|parked|manual> st=<TRACK|NEAR|HOLD>`
at 2 Hz and `ST ...` at 1 Hz. Scenarios: `circle`, `overhead`, `flyaway`, `dropout`
(`--no-home` tests the parked-position fallback).

## Settings, battery, status

`config` lists every runtime setting (`CFG key value unit`, `(changed)` = differs from
config.h). `set <key> <value>` changes one (range-checked, applied at once), `save` writes
them to flash (NVS, only changed keys), `defaults` goes back to config.h values (not saved
until `save`). `north` and `trackerpos` are settings too; `trackerpos clear` goes back to
HOME_POSITION / the parked spot. `status` prints a full report (mode, fault reason, head,
tracker position, aircraft, target, battery, hall states, saved/unsaved).

Battery (GPIO 34): averaged, `WARN battery low` under `vbat_warn`, under `vbat_cut` for 2 s ->
FAULT + `home`/`zero` refused until the pack is above `vbat_warn` again. Under 3 V = no pack
(board on USB only, e.g. on the bench): a note, not a fault, unless it happens while the
drivers are on (pack pulled -> FAULT). Calibrate with a multimeter: `set vbat_cal <measured /
shown>`. Simulator builds take `set vbat <V>` instead of the ADC.

Drivers: `flt_wired 1` watches the DRV8825 FLT pins (GPIO 18/19, HARDWARE.md). Low for 50 ms with the drivers on ->
FAULT, drivers off. `ST ... flt=ok|pan|tilt|both|na` (`na` = not wired, so not known) and a `STATUS drivers` line.
Simulator builds: `set flt_pan 1`, `set flt_tilt 1`.

Motor direction: `pan_rev`, `tilt_rev` (0/1) turn a motor the other way, instead of swapping a coil. Only accepted while
that axis stands at 0 or has no start position yet; angles, limits and homing stay the same.

Overhead pass (`overhead_el`, default 75 deg): above it tilt covers for pan lag (takes the
tilt that puts the beam closest to the aircraft from where pan really is), and when the
pass is too close to overhead for pan to follow (closest approach < v / (2 x pan speed)),
pan turns early to the exit side. Simulated over 0-40 m offsets, 80/150 m, 22/30 m/s:
straight overhead 26-33 deg -> 9-16 deg worst error; side passes unchanged.

## Motion without motors

Without drivers, motors and hall sensors, the axis code can run against simulated ones
(`lib/motion/sim.h`): a stepper with the real speed/acceleration limits and a hall
sensor that sees a magnet band at a fixed true angle. The head "powers on" at a true
angle the firmware does not know (`SIM_PAN_START_DEG`), like the real thing.

```bash
# PC: home, then track the circling plane.
python3 tools/sim_plane.py --scenario circle --out - --parked 8 --cmd home --cmd track@12 \
    2>/dev/null | .pio/build/native/program feed 200 | python3 tools/tracker_view.py
# add a fake 3 deg slip at t=30 s: --cmd "set slip_pan 3@30"
```
On a bare ESP32, flash `esp32dev_sim` and type the same commands in `tracker_console.py`.
FastAccelStepper really generates STEP/DIR pulses on GPIO 25/26 and 27/14 (scope or LED
if you like); EN (GPIO 13) goes low on `home`/`zero` and high on any fault.

Console: `home` (hall homing, both axes, then park at 0/0), `zero` (head is at the mark
and level: take this as 0/0), `north <deg>`, `goto <az> <el>`, `track`, `stop`,
`set slip_pan|slip_tilt <deg>` and `set vbat <V>` (simulator only). Modes: `UNHOMED -> HOMING -> IDLE ->
TRACKING <-> HOLD`, `FAULT` (drivers off) on homing failure or drift above
`DRIFT_FAULT_DEG`. Homed TRK lines add `pan=<mech deg> head_az= head_el=`, which
`tracker_view.py` and `gz_tracker_bridge.py` now draw instead of the target.

## Bench test without hardware

```bash
python3 tools/bench_test.py     # ~95 s: every scenario through the firmware's own code, pass/fail
```
Cases: `circle`, `overhead`, `flyaway`, `dropout` (pointing error head vs. target, HOLD keeps
the head still), `drift` (2 deg slip corrected, 15 deg slip -> FAULT), `battery` (LOW, CUTOFF
-> FAULT, `home` refused), `persist` (`set`/`save`/`config`/`trackerpos`). Last run: all pass;
steady tracking p95 0.1-0.4 deg, straight-overhead pass max 9 deg, re-acquire after an 8 s
dropout settles within 3 s.

## Field tests

```bash
python3 tools/tracker_console.py --serial /dev/ttyUSB0 \
    | python3 tools/field_log.py --mav udpin:127.0.0.1:14571 --out flight1.csv --mark-file marks.txt
```
One CSV row per TRK line with SiK RADIO_STATUS (RSSI/noise, ~dBm), aircraft position and
pointing error; summary (error stats, RSSI by distance) at Ctrl-C. Router endpoint 14571 is in
`tools/mavlink-router.tracker-udp.conf`. Notes template:
`docs/field-tests/TEMPLATE.md`.
