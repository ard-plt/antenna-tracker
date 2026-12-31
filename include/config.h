// Tunables. Degrees / seconds / metres in this file; radians only inside lib/tracker_math.
// Values marked GUESS are placeholders until bench or field data exists.
#pragma once
#include <stddef.h>
#include <stdint.h>

// ---- Serial ----
constexpr uint32_t USB_BAUD        = 115200;
constexpr uint32_t SIK_TAP_BAUD    = 57600;   // matches tools/mavlink-router.conf SiK endpoint
constexpr uint32_t STATUS_PERIOD_MS = 1000;   // status line at 1 Hz max (CLAUDE.md)
constexpr uint32_t TELEM_PRINT_PERIOD_MS = 500;  // TRK az/el line, 2 Hz (roadmap: 1-5 Hz)
constexpr size_t   USB_RX_BUFFER_BYTES   = 1024; // mavlink-router forwards every message

// ---- Position source ----
// USB:   MAVLink from mavlink-router on UART0, shared with the console (default).
// UART2: listen-only tap on the SiK ground radio TX line (GPIO 16). USB stays console only.
enum class PositionSource { kUsb, kUart2 };
constexpr PositionSource POSITION_SOURCE = PositionSource::kUsb;
constexpr uint8_t TARGET_SYSID = 0;  // 0 = follow the first vehicle HEARTBEAT (ignores GCS)

// ---- Mechanics (docs/HARDWARE.md "Motion numbers") ----
constexpr double MOTOR_FULL_STEPS_PER_REV = 200.0;
constexpr double MICROSTEPS               = 16.0;   // hard-wired M0=0 M1=0 M2=1
constexpr double GEAR_RATIO               = 85.0 / 17.0;  // 5:1, both axes: 17-tooth pinion, 85-tooth gear
constexpr double STEPS_PER_DEG =
    MOTOR_FULL_STEPS_PER_REV * MICROSTEPS * GEAR_RATIO / 360.0;  // 44.44 steps/deg
// 1 = this motor turns the other way (one gear pair reverses it). Runtime: `set pan_rev 1`, `set tilt_rev 1`.
constexpr double PAN_REVERSED  = 0.0;  // GUESS: check on the mechanism (pan + = clockwise from above)
constexpr double TILT_REVERSED = 0.0;  // GUESS: check on the mechanism (tilt + = up)
constexpr uint16_t DIR_CHANGE_DELAY_US = 20;  // DRV8825 needs >=650 ns DIR setup; margin

constexpr double PAN_LIMIT_DEG     = 270.0;  // soft limits +/-PAN_LIMIT_DEG from pan zero
constexpr double PAN_UNWIND_MARGIN_DEG = 3.0;  // GUESS: hold at limit instead of unwinding
                                               // while target is this close past it
constexpr double TILT_MIN_DEG      = 0.0;
constexpr double TILT_MAX_DEG      = 90.0;

constexpr double PAN_MAX_SPEED_DEG_S  = 90.0;  // brief target 60-90 deg/s
constexpr double TILT_MAX_SPEED_DEG_S = 45.0;  // brief target 30-45 deg/s
constexpr double PAN_ACCEL_DEG_S2     = 180.0; // GUESS: tune on the bench (Phase 3)
constexpr double TILT_ACCEL_DEG_S2    = 90.0;  // GUESS: tune on the bench (Phase 4)

// ---- Homing / drift ----
constexpr double PAN_HALL_OFFSET_DEG  = 0.0;   // GUESS: measured after assembly
constexpr double TILT_HALL_OFFSET_DEG = 0.0;   // GUESS: measured after assembly
constexpr double DRIFT_WARN_DEG       = 1.0;   // GUESS: half the +/-2 deg pointing budget
constexpr double DRIFT_FAULT_DEG      = 10.0;  // GUESS: more than this = lost steps or a slipped gear -> FAULT

// Where the magnets sit is up to the mechanics. Approach dir = direction of the
// final slow pass; its rising hall edge is the reference (also for the drift check).
constexpr int    PAN_HOME_APPROACH_DIR  = +1;     // GUESS
constexpr int    TILT_HOME_APPROACH_DIR = -1;     // GUESS: tilt magnet at the bottom (0 deg)
// Pan searches zig-zag around where it is (+20, -20, +40, -40, ... up to the max).
// The hall cannot tell turns apart: the head must be within ~170 deg of the mark
// at power-on (turn it by hand while the drivers are still off).
constexpr double PAN_HOME_SEEK_FIRST_DEG = 20.0;
constexpr double PAN_HOME_SEEK_MAX_DEG   = 180.0;
constexpr double TILT_HOME_SEEK_MAX_DEG  = 120.0; // tilt searches downward only
constexpr double PAN_HOME_SEEK_SPEED_DEG_S  = 30.0;  // GUESS
constexpr double TILT_HOME_SEEK_SPEED_DEG_S = 15.0;  // GUESS
constexpr double HOME_SLOW_SPEED_DEG_S   = 3.0;   // final approach, sets edge repeatability
constexpr double HOME_BACKOFF_DEG        = 5.0;
constexpr double HOME_LEG_MAX_DEG        = 60.0;  // backoff / slow approach give up after this
constexpr uint32_t HOME_TIMEOUT_MS       = 120000;

// Overhead pass (lib/motion/tracker_ctl.h): above this elevation tilt covers for
// pan lag, and on passes too close for pan to follow, pan turns early. 90 = off.
constexpr double OVERHEAD_EL_DEG        = 75.0;  // GUESS
constexpr double OVERHEAD_MIN_SPEED_MPS = 3.0;

constexpr double TRACK_DEADBAND_DEG = 0.05;  // re-command an axis when its target moves more
constexpr uint32_t AIM_PERIOD_MS    = 20;    // tracking target update, 50 Hz

// ---- Hall source ----
// Real sensors on PIN_HALL_*, or simulated ones (build env esp32dev_sim, -DHALL_SIM=1)
// so homing and the drift check can run on a bare board with no motors or sensors.
#if defined(HALL_SIM)
constexpr bool HALL_SIMULATED = true;
#else
constexpr bool HALL_SIMULATED = false;
#endif
constexpr double SIM_PAN_START_DEG   = 25.0;  // true angle at power-on (firmware doesn't know it)
constexpr double SIM_TILT_START_DEG  = 20.0;
constexpr double SIM_PAN_HALL_WIDTH_DEG  = 6.0;
constexpr double SIM_TILT_HALL_WIDTH_DEG = 5.0;

// ---- Pointing / prediction ----
constexpr double   MIN_TRACK_DIST_M   = 15.0;  // GUESS: closer than this -> hold last pointing
constexpr uint32_t LINK_LATENCY_MS    = 250;   // GUESS: SiK 57600 + router + parse
constexpr uint32_t DEADRECKON_MAX_MS  = 3000;  // GUESS: then HOLD
constexpr double   TURN_PREDICT       = 1.0;   // 1 = predict along turns, 0 = straight line
constexpr double   TRACKER_HEIGHT_M   = 1.5;   // GUESS: antenna height above take-off point

// ---- Battery (3S Li-ion) ----
constexpr double VBAT_DIVIDER_RATIO = (100.0 + 33.0) / 33.0;  // 12.6 V -> 3.13 V
constexpr double VBAT_WARN_V        = 10.2;
constexpr double VBAT_CUTOFF_V      = 9.6;
constexpr double VBAT_CAL           = 1.0;   // set vbat_cal after checking with a multimeter
constexpr double VBAT_NOPACK_V      = 3.0;   // below: no pack, board on USB only
constexpr double VBAT_HYST_V        = 0.2;
constexpr uint32_t VBAT_CUTOFF_HOLD_MS = 2000;  // short dips (motor start) don't cut off
constexpr uint32_t VBAT_TAU_MS      = 1000;  // averaging
constexpr uint32_t VBAT_PERIOD_MS   = 50;    // ADC read period
constexpr double SIM_VBAT_V         = 11.8;  // simulator builds: `set vbat <V>` to change

// ---- Driver fault pins (DRV8825 FLT) ----
constexpr double FLT_WIRED          = 0.0;   // `set flt_wired 1` once both FLT wires are fitted
constexpr uint32_t FLT_HOLD_MS      = 50;    // low this long = real, not a noise spike

// ---- Status LED ----
constexpr uint32_t LED_HEARTBEAT_PERIOD_MS = 1000;
constexpr uint32_t LED_HEARTBEAT_ON_MS     = 50;
