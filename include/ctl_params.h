// config.h -> motion library parameters. Shared by the firmware and the host
// harness (src/native/), so both run with the same numbers.
#pragma once

#include "config.h"
#include "sim.h"
#include "tracker_ctl.h"
#include "tracker_state.h"

inline trk::CtlParams make_ctl_params() {
  trk::CtlParams p{};
  p.pan = trk::AxisParams{STEPS_PER_DEG, -PAN_LIMIT_DEG, PAN_LIMIT_DEG, PAN_MAX_SPEED_DEG_S,
                          PAN_ACCEL_DEG_S2};
  p.tilt = trk::AxisParams{STEPS_PER_DEG, TILT_MIN_DEG, TILT_MAX_DEG, TILT_MAX_SPEED_DEG_S,
                           TILT_ACCEL_DEG_S2};
  // Axis angle of the hall edge: pan zero = hall edge + offset.
  p.pan_home = trk::HomingParams{0,
                                 PAN_HOME_SEEK_FIRST_DEG,
                                 PAN_HOME_SEEK_MAX_DEG,
                                 PAN_HOME_SEEK_SPEED_DEG_S,
                                 HOME_SLOW_SPEED_DEG_S,
                                 PAN_HOME_APPROACH_DIR,
                                 HOME_BACKOFF_DEG,
                                 HOME_LEG_MAX_DEG,
                                 -PAN_HALL_OFFSET_DEG,
                                 HOME_TIMEOUT_MS};
  p.tilt_home = trk::HomingParams{TILT_HOME_APPROACH_DIR,
                                  0.0,
                                  TILT_HOME_SEEK_MAX_DEG,
                                  TILT_HOME_SEEK_SPEED_DEG_S,
                                  HOME_SLOW_SPEED_DEG_S,
                                  TILT_HOME_APPROACH_DIR,
                                  HOME_BACKOFF_DEG,
                                  HOME_LEG_MAX_DEG,
                                  -TILT_HALL_OFFSET_DEG,
                                  HOME_TIMEOUT_MS};
  p.pan_unwind_margin_deg = PAN_UNWIND_MARGIN_DEG;
  p.drift_warn_deg = DRIFT_WARN_DEG;
  p.drift_fault_deg = DRIFT_FAULT_DEG;
  p.track_deadband_deg = TRACK_DEADBAND_DEG;
  return p;
}

inline trk::TrackerParams make_tracker_params() {
  return trk::TrackerParams{MIN_TRACK_DIST_M, LINK_LATENCY_MS, DEADRECKON_MAX_MS,
                            TRACKER_HEIGHT_M, TARGET_SYSID};
}

// Simulated hall bands, placed where the real magnets would be.
inline trk::SimHall sim_pan_hall() {
  return trk::SimHall{-PAN_HALL_OFFSET_DEG, SIM_PAN_HALL_WIDTH_DEG, PAN_HOME_APPROACH_DIR};
}
inline trk::SimHall sim_tilt_hall() {
  return trk::SimHall{-TILT_HALL_OFFSET_DEG, SIM_TILT_HALL_WIDTH_DEG, TILT_HOME_APPROACH_DIR};
}

// What the tracker should point at, from the telemetry side.
inline trk::Aim aim_from(const trk::TrackOutput& o) {
  const bool ok = o.have_fix && o.origin != trk::OriginSource::kNone &&
                  o.state != trk::PredictState::kHold && o.pointing.valid;
  return trk::Aim{ok, o.pointing.az_deg, o.pointing.el_deg};
}

inline const char* track_state_name(const trk::TrackOutput& o) {
  return o.state == trk::PredictState::kHold ? "HOLD" : o.pointing.valid ? "TRACK" : "NEAR";
}
