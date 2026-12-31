# Antenna tracker firmware (software complete; hardware bring-up open)

Firmware and tools for the antenna tracker. Rules are in `CLAUDE.md`; hardware, wiring
and bring-up steps are in `docs/` (HARDWARE.md, BRINGUP.md, ROADMAP.md).

## Mechanical design

3D-printed PETG parts, 5:1 gears on both axes. The pictures are rendered from the print files; the 3D files
themselves are not in this repo. The dark blocks are the two NEMA 17 motors, drawn as plain shapes. Cables, screws
and the antenna are not shown.

| Front | Back |
|---|---|
| ![Assembled tracker, front](docs/images/mechanics/assembled-front.png) | ![Assembled tracker, back](docs/images/mechanics/assembled-back.png) |

<details>
<summary>Exploded view and single parts</summary>

![Exploded view](docs/images/mechanics/exploded.png)

The 12 printed parts, not to a common scale (one picture each in `docs/images/mechanics/`):

![The 12 printed parts](docs/images/mechanics/parts-overview.png)

</details>

## Build and test

```bash
pio test -e native          # 91 host unit tests (math, telemetry, motion, settings, battery, app)
pio run  -e esp32dev        # firmware (real hall sensors on GPIO 32/33)
pio run  -e esp32dev_sim    # same firmware, simulated hall sensors: runs on a bare board
pio run  -e native          # host tools (run again after `pio test`, which overwrites the binary), then:
.pio/build/native/program calc 40.0 30.0 100 39.9 29.85 400     # one-shot az/el
python3 tools/sim_plane.py --scenario circle --out - | .pio/build/native/program feed
                            # firmware telemetry path on the PC, no board needed
```

### Bench test without hardware (Phase 6)

```bash
python3 tools/bench_test.py     # ~95 s: every scenario through the firmware's own code, pass/fail
```
Cases: `circle`, `overhead`, `flyaway`, `dropout` (pointing error head vs. target, HOLD keeps
the head still), `drift` (2 deg slip corrected, 15 deg slip -> FAULT), `battery` (LOW, CUTOFF
-> FAULT, `home` refused), `persist` (`set`/`save`/`config`/`trackerpos`). Last run: all pass;
steady tracking p95 0.1-0.4 deg, straight-overhead pass max 9 deg, re-acquire after an 8 s
dropout settles within 3 s.

### Settings, battery, status (Phase 5)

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

### Field tests (Phase 6)

```bash
python3 tools/tracker_console.py --serial /dev/ttyUSB0 \
    | python3 tools/field_log.py --mav udpin:127.0.0.1:14571 --out flight1.csv --mark-file marks.txt
```
One CSV row per TRK line with SiK RADIO_STATUS (RSSI/noise, ~dBm), aircraft position and
pointing error; summary (error stats, RSSI by distance) at Ctrl-C. Router endpoint 14571 is in
`tools/mavlink-router.tracker-udp.conf`. Notes template:
`docs/field-tests/TEMPLATE.md`.

### Motion without motors (Phase 3)

No drivers, motors or hall sensors yet, so the axis code runs against simulated ones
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

### With the board (Phase 2, no motors)

```bash
# 1. fake plane straight into the ESP32, prints the tracker's TRK/ST lines
python3 tools/sim_plane.py --scenario circle --out /dev/ttyUSB0
# 2. real telemetry: mavlink-router -> UDP 14570 -> tracker_console.py -> ESP32
#    (router config: tools/mavlink-router.tracker-udp.conf)
python3 tools/tracker_console.py --serial /dev/ttyUSB0 --udp-port 14570
```
### Watch it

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

## What is here

| Path | What |
|---|---|
| `include/pins.h` | Pin map from HARDWARE.md (DevKit V1, plus the ESP32-S3 fallback) |
| `include/config.h` | Tunables. Anything marked `GUESS` needs a real number |
| `src/main.cpp` | Hardware glue only: serial (USB, or UART2 tap via `POSITION_SOURCE`), stepper engine, hall pins (or simulated), battery ADC, EN pin, LED. Drivers disabled first thing at boot |
| `src/nvs_store.h` | Settings flash store (Preferences, namespace `tracker`) |
| `include/ctl_params.h` | config.h -> default settings and app/motion parameters, shared by firmware and host harness |
| `lib/app/tracker_app.h` | The whole tracker minus hardware: console, settings + save, battery, telemetry -> aim -> axes, TRK/ST/STATUS/CFG lines. Firmware and host harness run this same code |
| `src/fas_stepper.h` | FastAccelStepper behind `StepperIf`. Turns a reversing `moveTo` (ignored by FAS) into brake-then-move |
| `src/native/main.cpp` | Host-only `calc` and `feed` tools (not built for the ESP32). `feed` runs the motion code on simulated axes |
| `lib/motion/` | Arduino-free, tested on the host |
| `  axis.h` | Degrees on top of steps, soft limits, a software offset for homing/zero/drift (the motor step counter is never rewritten) |
| `  homing.h` | Hall homing: seek (pan zig-zags +/-20, 40, 80, 160, 180 around the start; tilt searches down), back off, slow approach, rising edge = `-HALL_OFFSET_DEG`. Drift check on every forward hall pass |
| `  tracker_ctl.h` | Mode state machine + home/zero/north/goto/track/stop. Tracking: `choose_pan` from the current pan target, tilt clamped 0-90, no motion in NEAR/HOLD |
| `  sim.h` | Simulated stepper, hall sensor and axis (truth + injected slip) |
| `  settings.h` | Runtime settings table (key, range, unit), load/save over a `KvStore` |
| `  battery.h` | Averaged pack voltage -> OK / LOW / CUTOFF (latched, 2 s hold) / NOPACK |
| `tools/bench_test.py` | Phase 6 bench test on the PC, pass/fail |
| `tools/predict_compare.py` | Straight-line against turn-aware prediction on made-up or recorded flights, using the C++ code |
| `tools/sitl_track.py` | Records such a flight from ArduPlane SITL (own ports) |
| `tools/field_log.py` | Field-test CSV logger (TRK + SiK RSSI + position) |
| `lib/telemetry/` | Arduino-free, uses MAVLink c_library_v2 (pinned commit) |
| `  stream_split.h` | One byte stream -> MAVLink frames + console text lines. Bytes inside a frame never become text |
| `  tracker_state.h` | Follows the first vehicle HEARTBEAT (QGC/GCS heartbeats ignored, or fixed `TARGET_SYSID`), keeps the last GLOBAL_POSITION_INT, picks the tracker position: `trackerpos` > HOME_POSITION > where the plane sat while disarmed. Then lead prediction + az/el |
| `tools/sim_plane.py` | Fake ArduPlane, prints truth az/el to stderr |
| `tools/tracker_console.py` | Owns the USB port: MAVLink from mavlink-router (UDP) in, tracker text out, your typed commands in. Never sends anything toward the aircraft |
| `lib/tracker_math/` | Pure C++, no Arduino |
| `  geo.h` | lat/lon/alt to local ENU. Exact WGS84 via ECEF, so no flat-earth limit and earth curvature is included (about -31 m at 20 km) |
| `  pointing.h` | ENU to az/el/distance. Az 0 = true north, clockwise. Too close (< `min_dist_m`) returns `valid=false` and the previous az/el; straight overhead keeps the previous az with el 90. No NaN |
| `  predict.h` | Lead = velocity x (fix age + latency). After `DEADRECKON_MAX_MS` it returns HOLD at the last fix. millis() wrap safe |
| `  turn_filter.h` | Kalman filter (velocity east/north, turn rate) so prediction follows a turn. `set turn_pred 0` = straight line. In ArduPlane SITL it halves the error after a dropout in turns; in straight flight it is slightly worse. Not flown yet |
| `  cablewrap.h` | Az to pan angle inside +/-`PAN_LIMIT_DEG`: shortest legal move, unwind the long way when needed, wait at the limit while the target is within `PAN_UNWIND_MARGIN_DEG` past it. `north` offset and tilt clamp |
| `  console.h` | Line parser for status/home/zero/north/trackerpos/goto/track/stop/set/save/help, no heap |
| `test/` | Unity tests. Geo is checked against exact WGS84 values computed separately in Python (incl. 17-19 km, dateline, southern hemisphere) |

## Choices and guesses to confirm

1. **Exact ECEF instead of flat-earth.** CLAUDE.md says flat-earth is OK under 20 km; exact costs a
   few more trig calls and removes the range limit. Needs `double` (software on ESP32, fine at fix rate).
2. **Altitude reference.** `GLOBAL_POSITION_INT.relative_alt` is relative to home. Plan: aircraft
   `rel_alt_m` vs tracker at `TRACKER_HEIGHT_M` (guess 1.5 m) above the take-off point.
3. **`home` vs `trackerpos`.** CLAUDE.md uses `home <lat> <lon> <alt>` in one place and `home` = run
   homing in another. Here `home` runs homing and `trackerpos` sets the position, as in ROADMAP.
4. Guessed numbers in `config.h`: latency 250 ms, dead-reckon 3 s, min distance 15 m, unwind margin 3 deg,
   accelerations, drift warn 1 deg, hall offsets 0.
5. ESP32-S3 has no LED pin in HARDWARE.md, so the LED is off there.
6. Altitudes are AMSL on both sides (GLOBAL_POSITION_INT.alt vs home alt + 1.5 m), which is the same as
   using relative_alt. `trackerpos <lat> <lon> <alt>` takes the antenna's AMSL altitude.

## Phase 3 notes (software done, hardware items open)

- **Still needs the hardware:** DRV8825 Vref, motor direction (flip with the DIR wiring or
  `setDirectionPin`), EN level at boot, real speed/acceleration, holding torque with the
  ~400 g payload, real `STEPS_PER_DEG` and hall offsets.
- **Pan homing needs the head within ~170 deg of the mark at power-on.** The hall sees the
  magnet once per turn and cannot tell turns apart; from further away it may find the
  magnet one turn off and the cable-wrap limits would be shifted by 360 deg. Turn the head
  near the mark by hand (drivers are off at boot) before `home`.
- **Magnet placement is a GUESS** (`PAN/TILT_HOME_APPROACH_DIR`): pan reference = edge met
  turning clockwise; tilt magnet at the bottom (0 deg), edge met moving down. Tell the
  mechanic, or change the two constants.
- **Drift check** only uses crossings in the approach direction (the other side of the band
  is one magnet-width away). The edge is taken halfway between two loop samples. On the
  ESP32, FastAccelStepper's position runs slightly ahead of the step pin at speed, so expect
  a small speed-dependent error there; measure it on the bench before trusting `DRIFT_WARN_DEG`.
- `goto` is allowed only when homed or zeroed.
- Tilt shares the axis code (limits 0-90), so Phase 4's software is done too; only the
  holding check with the payload is open.

## Phase 2 notes

- **USB port conflict.** If mavlink-router opens the ESP32 port (current `tools/mavlink-router.conf`),
  nobody can read the TRK lines or type commands. `tools/tracker_console.py` + the UDP router config
  fixes that. The old config file was not changed.
- **HOME_POSITION** is only seen when the autopilot sends it (QGC asks for it). Without it the tracker
  uses where the plane sat while disarmed, or `trackerpos`.
- **Host check vs simulator truth:** within 0.3 deg once settled, including 2 s dropouts (dead
  reckoning). Differences up to ~1.5 deg close in and ~3.5 deg right overhead are the intended
  250 ms lead. After 3 s without a fix it holds (`st=HOLD`).
- **Overhead pass:** azimuth flips 180 deg at the top (tilt only goes to 90 deg). That is Phase 5's
  overhead-pass strategy.
- **ArduCopter SITL check (laptop, 2026-12-07):** locked to sysid 1 and ignored the GCS heartbeat,
  12 552 messages with no CRC errors, az/el followed a 30 m climb and a 100 m move north. HOME_POSITION
  arrived by itself when the EKF origin was set, but **no GLOBAL_POSITION_INT came until a GCS requested
  data streams**. In the field the tracker relies on QGC (through mavlink-router) or the `SR1_*` stream
  rates on the Cube's SiK telemetry port.
- **ArduPlane SITL through mavlink-router (laptop, 2026-12-07):** ArduPlane streams everything at
  1 Hz by default, so positions flowed with no request (fix age up to ~650 ms); at 4 Hz ages stayed
  under ~260 ms. HOME_POSITION repeated every ~6 s while disarmed, not after arming. 18 753 messages,
  no CRC errors, locked to sysid 1, az/el followed TAKEOFF, GUIDED legs to ~480 m and RTL.
  **Before flying:** set the position stream on the SiK port to 3-5 Hz: `SR1_POSITION` on older
  firmware, `MAV2_POSITION`-style `MAVn_*` parameters on 4.8+ (check which port number is TELEM1).
- **For Phase 3/4:** while NEAR/HOLD the tracker repeats the last valid az/el, which can be -90 deg
  elevation from a GPS fix taken while parked. The axis code must clamp tilt to 0-90 deg
  (`clamp_tilt_deg`) and not move while NEAR.

## License

MIT, see `LICENSE`. It covers the code and documentation, not the mechanical design or its pictures in
`docs/images/mechanics/`.
