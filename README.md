# Antenna tracker firmware (Phases 0, 1, 2)

New code for the antenna tracker. Docs and rules live next door in
`../antenna-tracker-claude-code/antenna-tracker/` (CLAUDE.md, docs/HARDWARE.md,
docs/ROADMAP.md); nothing there was changed.

```bash
pio test -e native          # 41 host unit tests (tracker_math + telemetry)
pio run  -e esp32dev        # firmware
pio run  -e native          # host tools (run again after `pio test`, which overwrites the binary), then:
.pio/build/native/program calc 40.0 30.0 100 39.9 29.85 400     # one-shot az/el
python3 tools/sim_plane.py --scenario circle --out - | .pio/build/native/program feed
                            # firmware telemetry path on the PC, no board needed
```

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
| `src/main.cpp` | Drivers held disabled, non-blocking loop, LED heartbeat, 1 Hz `ST` line, 2 Hz `TRK` line, MAVLink in on USB (or UART2 tap, `POSITION_SOURCE` in config.h), console (`help`, `status`, `trackerpos` work; the rest answer `ERR not implemented yet`) |
| `src/native/main.cpp` | Host-only `calc` and `feed` tools (not built for the ESP32) |
| `lib/telemetry/` | Arduino-free, uses MAVLink c_library_v2 (pinned commit) |
| `  stream_split.h` | One byte stream -> MAVLink frames + console text lines. Bytes inside a frame never become text |
| `  tracker_state.h` | Follows the first vehicle HEARTBEAT (QGC/GCS heartbeats ignored, or fixed `TARGET_SYSID`), keeps the last GLOBAL_POSITION_INT, picks the tracker position: `trackerpos` > HOME_POSITION > where the plane sat while disarmed. Then lead prediction + az/el |
| `tools/sim_plane.py` | Fake ArduPlane, prints truth az/el to stderr |
| `tools/tracker_console.py` | Owns the USB port: MAVLink from mavlink-router (UDP) in, tracker text out, your typed commands in. Never sends anything toward the aircraft |
| `lib/tracker_math/` | Pure C++, no Arduino |
| `  geo.h` | lat/lon/alt to local ENU. Exact WGS84 via ECEF, so no flat-earth limit and earth curvature is included (about -31 m at 20 km) |
| `  pointing.h` | ENU to az/el/distance. Az 0 = true north, clockwise. Too close (< `min_dist_m`) returns `valid=false` and the previous az/el; straight overhead keeps the previous az with el 90. No NaN |
| `  predict.h` | Lead = velocity x (fix age + latency). After `DEADRECKON_MAX_MS` it returns HOLD at the last fix. millis() wrap safe |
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
- `trackerpos` is kept in RAM until Phase 5 adds NVS.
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
