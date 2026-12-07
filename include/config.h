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
constexpr double BELT_RATIO               = 4.0;    // 1:4 belt reduction
constexpr double STEPS_PER_DEG =
    MOTOR_FULL_STEPS_PER_REV * MICROSTEPS * BELT_RATIO / 360.0;  // 35.56 steps/deg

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

// ---- Pointing / prediction ----
constexpr double   MIN_TRACK_DIST_M   = 15.0;  // GUESS: closer than this -> hold last pointing
constexpr uint32_t LINK_LATENCY_MS    = 250;   // GUESS: SiK 57600 + router + parse
constexpr uint32_t DEADRECKON_MAX_MS  = 3000;  // GUESS: then HOLD
constexpr double   TRACKER_HEIGHT_M   = 1.5;   // GUESS: antenna height above take-off point

// ---- Battery (3S Li-ion) ----
constexpr double VBAT_DIVIDER_RATIO = (100.0 + 33.0) / 33.0;  // 12.6 V -> 3.13 V
constexpr double VBAT_WARN_V        = 10.2;
constexpr double VBAT_CUTOFF_V      = 9.6;

// ---- Status LED ----
constexpr uint32_t LED_HEARTBEAT_PERIOD_MS = 1000;
constexpr uint32_t LED_HEARTBEAT_ON_MS     = 50;
