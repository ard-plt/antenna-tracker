# Roadmap

Work top to bottom. Code lives in `../../../antenna-tracker-fw/` (Phases 0-2 done 2026-12-07; Phase 3/4 software done 2026-12-09 on simulated motors and hall sensors; Phase 5 and the no-hardware part of Phase 6 done 2026-12-09; hardware items open). Each phase ends with: build passes, `pio test -e native` passes, checkboxes
ticked, commit.

## Phase 0 — Skeleton
- [x] PlatformIO project builds for `esp32dev` and `native`
- [x] `include/pins.h` and `include/config.h` from docs/HARDWARE.md
- [x] Non-blocking main loop, LED heartbeat, 1 Hz status line over USB serial

## Phase 1 — Math (host only, test-first)
- [x] `geo.h`: lat/lon/alt → local ENU relative to tracker home
- [x] `pointing.h`: ENU → azimuth/elevation, distance≈0 and overhead handled
- [x] `predict.h`: lead prediction with velocity + latency, dead-reckoning timeout
- [x] `turn_filter.h`: turn-aware prediction (Kalman filter), compared with straight-line in SITL
- [x] `cablewrap.h`: shortest legal pan move within ±PAN_LIMIT_DEG, unwind logic
- [x] `console.h`: serial command parser
- [x] Unit tests for all of the above

## Phase 2 — Telemetry in (no motors)
- [x] MAVLink parser on UART0 (USB) sharing the port with the text console
- [x] UART2 listen-only tap source behind a config flag
- [x] Print az/el/dist + fix age at 1–5 Hz
- [x] `tools/sim_plane.py`: circle, overhead, flyaway, dropout scenarios
- [x] Test with ArduPilot SITL through mavlink-router (ArduCopter SITL passed 2026-12-07 without mavlink-router; ArduPlane 4.8.0-dev SITL through mavlink-router v4-19-g5e38c7a passed 2026-12-07)

## Phase 3 — Pan axis
- [ ] DRV8825 bring-up: set Vref, check direction, EN behaviour at boot (waiting on hardware)
- [x] FastAccelStepper motion with speed/accel limits, `goto` command (simulated axes; real motors untested)
- [x] Hall homing (fast approach, back off, slow approach) + manual `zero` fallback (simulated hall)
- [x] Drift check on every hall pass (simulated slip)
- [x] Cable-wrap limits enforced

## Phase 4 — Tilt axis
- [x] Same as pan, limits 0–90° (shared axis code, simulated)
- [ ] Holding check with full antenna payload (no sag when idle — keep drivers enabled while tracking)

## Phase 5 — Tracking
- [x] Mode state machine (UNHOMED/HOMING/IDLE/TRACKING/HOLD/FAULT) — done in Phase 3 (`lib/motion/tracker_ctl.h`)
- [x] Tracker position from HOME_POSITION or `trackerpos` command, saved in NVS
- [x] North alignment (`north <deg>`), saved in NVS
- [x] Minimum-distance deadband, overhead-pass strategy
- [x] Battery monitor: warn 10.2 V, cutoff 9.6 V (simulated voltage; ADC scale to check with a multimeter)

## Phase 6 — Field test
- [x] Bench test with sim (`tools/bench_test.py`, all cases pass)
- [ ] Walk/car test with a handheld GPS MAVLink source (waiting on hardware)
- [ ] Flight test: pointing error vs RSSI, notes in docs/field-tests/ (logger `tools/field_log.py` and `TEMPLATE.md` ready)
