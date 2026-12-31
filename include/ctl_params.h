// config.h -> app/motion parameters. Shared by the firmware and the host
// harness (src/native/), so both run with the same numbers.
#pragma once

#include "config.h"
#include "settings.h"
#include "sim.h"
#include "tracker_app.h"

// Values that can be changed at runtime (`set`, saved with `save`).
inline trk::Settings default_settings() {
  trk::Settings s{};
  s.north_deg = 0.0;
  s.trk_set = 0.0;
  s.trk_lat = s.trk_lon = s.trk_alt = 0.0;
  s.tracker_h_m = TRACKER_HEIGHT_M;
  s.latency_ms = LINK_LATENCY_MS;
  s.deadreckon_ms = DEADRECKON_MAX_MS;
  s.min_dist_m = MIN_TRACK_DIST_M;
  s.turn_pred = TURN_PREDICT;
  s.overhead_el = OVERHEAD_EL_DEG;
  s.pan_speed = PAN_MAX_SPEED_DEG_S;
  s.pan_accel = PAN_ACCEL_DEG_S2;
  s.tilt_speed = TILT_MAX_SPEED_DEG_S;
  s.tilt_accel = TILT_ACCEL_DEG_S2;
  s.pan_rev = PAN_REVERSED;
  s.tilt_rev = TILT_REVERSED;
  s.pan_hall_off = PAN_HALL_OFFSET_DEG;
  s.tilt_hall_off = TILT_HALL_OFFSET_DEG;
  s.drift_warn = DRIFT_WARN_DEG;
  s.drift_fault = DRIFT_FAULT_DEG;
  s.vbat_warn = VBAT_WARN_V;
  s.vbat_cut = VBAT_CUTOFF_V;
  s.vbat_cal = VBAT_CAL;
  s.flt_wired = FLT_WIRED;
  return s;
}

inline trk::CtlParams make_ctl_params() {
  trk::CtlParams p{};
  p.pan = trk::AxisParams{STEPS_PER_DEG, -PAN_LIMIT_DEG, PAN_LIMIT_DEG, PAN_MAX_SPEED_DEG_S,
                          PAN_ACCEL_DEG_S2, PAN_REVERSED > 0.5};
  p.tilt = trk::AxisParams{STEPS_PER_DEG, TILT_MIN_DEG, TILT_MAX_DEG, TILT_MAX_SPEED_DEG_S,
                           TILT_ACCEL_DEG_S2, TILT_REVERSED > 0.5};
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
  p.overhead_el_deg = OVERHEAD_EL_DEG;
  p.overhead_min_speed_mps = OVERHEAD_MIN_SPEED_MPS;
  return p;
}

inline trk::AppConfig make_app_config(bool simulated, uint32_t trk_period_ms) {
  trk::AppConfig c{};
  c.ctl = make_ctl_params();
  c.target_sysid = TARGET_SYSID;
  c.battery = trk::BatteryParams{VBAT_WARN_V, VBAT_CUTOFF_V, VBAT_NOPACK_V, VBAT_HYST_V,
                                 VBAT_CUTOFF_HOLD_MS, VBAT_TAU_MS};
  c.aim_period_ms = AIM_PERIOD_MS;
  c.trk_period_ms = trk_period_ms;
  c.status_period_ms = STATUS_PERIOD_MS;
  c.simulated = simulated;
  c.sim_vbat_v = SIM_VBAT_V;
  c.flt_hold_ms = FLT_HOLD_MS;
  return c;
}

// Simulated hall bands, placed where the real magnets would be.
inline trk::SimHall sim_pan_hall() {
  return trk::SimHall{-PAN_HALL_OFFSET_DEG, SIM_PAN_HALL_WIDTH_DEG, PAN_HOME_APPROACH_DIR};
}
inline trk::SimHall sim_tilt_hall() {
  return trk::SimHall{-TILT_HALL_OFFSET_DEG, SIM_TILT_HALL_WIDTH_DEG, TILT_HOME_APPROACH_DIR};
}
