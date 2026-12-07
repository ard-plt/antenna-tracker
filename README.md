# Antenna tracker firmware (Phases 0 + 1)

New code for the antenna tracker. Docs and rules live next door in
`../antenna-tracker-claude-code/antenna-tracker/` (CLAUDE.md, docs/HARDWARE.md,
docs/ROADMAP.md); nothing there was changed.

```bash
pio test -e native          # 30 host unit tests for lib/tracker_math
pio run  -e esp32dev        # firmware
pio run  -e native && .pio/build/native/program 40.0 30.0 100 39.9 29.85 400
                            # pointing calculator: tracker lat lon alt, aircraft lat lon alt
```

## What is here

| Path | What |
|---|---|
| `include/pins.h` | Pin map from HARDWARE.md (DevKit V1, plus the ESP32-S3 fallback) |
| `include/config.h` | Tunables. Anything marked `GUESS` needs a real number |
| `src/main.cpp` | Phase 0: drivers held disabled, non-blocking loop, LED heartbeat, 1 Hz `ST ...` line, console that parses commands (`help`, `status` work; the rest answer `ERR not implemented yet`) |
| `src/native/main.cpp` | Host-only az/el calculator (not built for the ESP32) |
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
6. `c_library_v2` is commented out of `lib_deps` until Phase 2 needs it.
