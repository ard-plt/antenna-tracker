# Code layout and design notes

## Files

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

1. **Exact ECEF instead of flat-earth.** Flat-earth would be OK under 20 km; exact costs a
   few more trig calls and removes the range limit. Needs `double` (software on ESP32, fine at fix rate).
2. **Altitude reference.** `GLOBAL_POSITION_INT.relative_alt` is relative to home. Plan: aircraft
   `rel_alt_m` vs tracker at `TRACKER_HEIGHT_M` (guess 1.5 m) above the take-off point.
3. **`home` vs `trackerpos`.** `home` runs homing, `trackerpos` sets the tracker position.
4. Guessed numbers in `config.h`: latency 250 ms, dead-reckon 3 s, min distance 15 m, unwind margin 3 deg,
   accelerations, drift warn 1 deg, hall offsets 0.
5. ESP32-S3 has no LED pin in HARDWARE.md, so the LED is off there.
6. Altitudes are AMSL on both sides (GLOBAL_POSITION_INT.alt vs home alt + 1.5 m), which is the same as
   using relative_alt. `trackerpos <lat> <lon> <alt>` takes the antenna's AMSL altitude.

## Motion and homing notes

- **Still needs the hardware:** DRV8825 Vref, motor direction (`pan_rev`, `tilt_rev`), EN level at boot, real speed/acceleration, holding torque with the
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

## Telemetry notes

- **USB port conflict.** If mavlink-router opens the ESP32 port itself,
  nobody can read the TRK lines or type commands. `tools/tracker_console.py` + the UDP router config
  fixes that.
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
