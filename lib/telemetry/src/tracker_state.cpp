#include "tracker_state.h"

namespace trk {

const char* origin_source_name(OriginSource s) {
  switch (s) {
    case OriginSource::kNone: return "none";
    case OriginSource::kParked: return "parked";
    case OriginSource::kHome: return "home";
    case OriginSource::kManual: return "manual";
  }
  return "?";
}

TrackerState::TrackerState(const TrackerParams& p) : params_(p) {}

void TrackerState::on_message(const mavlink_message_t& msg, uint32_t now_ms) {
  if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
    mavlink_heartbeat_t hb;
    mavlink_msg_heartbeat_decode(&msg, &hb);
    if (sysid_ == 0) {
      // QGC, the tracker console and other GCS-type nodes also send heartbeats.
      const bool is_vehicle = hb.autopilot != MAV_AUTOPILOT_INVALID && hb.type != MAV_TYPE_GCS;
      const bool wanted = params_.target_sysid == 0 || params_.target_sysid == msg.sysid;
      if (!is_vehicle || !wanted) return;
      sysid_ = msg.sysid;
    }
    if (msg.sysid != sysid_ || hb.autopilot == MAV_AUTOPILOT_INVALID) return;
    have_hb_ = true;
    last_hb_ms_ = now_ms;
    armed_ = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
    return;
  }

  if (sysid_ == 0 || msg.sysid != sysid_) return;

  if (msg.msgid == MAVLINK_MSG_ID_GLOBAL_POSITION_INT) {
    mavlink_global_position_int_t g;
    mavlink_msg_global_position_int_decode(&msg, &g);
    if (g.lat == 0 && g.lon == 0) return;  // no position yet
    fix_.lat_deg = g.lat * 1e-7;
    fix_.lon_deg = g.lon * 1e-7;
    fix_.alt_amsl_m = g.alt * 1e-3;
    fix_.rel_alt_m = g.relative_alt * 1e-3;
    fix_.vn_mps = g.vx * 0.01;  // NED, cm/s
    fix_.ve_mps = g.vy * 0.01;
    fix_.vd_mps = g.vz * 0.01;
    fix_.t_ms = now_ms;
    turn_.update(fix_.ve_mps, fix_.vn_mps, g.time_boot_ms, now_ms);
    have_fix_ = true;
    if (!armed_) {
      parked_ = {fix_.lat_deg, fix_.lon_deg, fix_.alt_amsl_m};
      have_parked_ = true;
    }
    return;
  }

  if (msg.msgid == MAVLINK_MSG_ID_HOME_POSITION) {
    mavlink_home_position_t h;
    mavlink_msg_home_position_decode(&msg, &h);
    if (h.latitude == 0 && h.longitude == 0) return;
    home_ = {h.latitude * 1e-7, h.longitude * 1e-7, h.altitude * 1e-3};
    have_home_ = true;
  }
}

void TrackerState::set_manual_origin(double lat_deg, double lon_deg, double alt_amsl_m) {
  manual_ = {lat_deg, lon_deg, alt_amsl_m};
  have_manual_ = true;
}

void TrackerState::clear_manual_origin() { have_manual_ = false; }

bool TrackerState::origin(GeoPoint* out, OriginSource* src) const {
  if (have_manual_) {
    *out = manual_;
    *src = OriginSource::kManual;
  } else if (have_home_) {
    *out = {home_.lat_deg, home_.lon_deg, home_.alt_m + params_.tracker_height_m};
    *src = OriginSource::kHome;
  } else if (have_parked_) {
    *out = {parked_.lat_deg, parked_.lon_deg, parked_.alt_m + params_.tracker_height_m};
    *src = OriginSource::kParked;
  } else {
    *src = OriginSource::kNone;
    return false;
  }
  return true;
}

TrackOutput TrackerState::update(uint32_t now_ms) {
  TrackOutput out{};
  out.have_fix = have_fix_;
  out.state = PredictState::kHold;
  out.pointing = {last_az_deg_, last_el_deg_, 0.0, 0.0, false};
  GeoPoint org{};
  if (!origin(&org, &out.origin) || !have_fix_) {
    out.age_ms = have_fix_ ? now_ms - fix_.t_ms : 0;
    return out;
  }

  // Altitudes are AMSL on both sides (GLOBAL_POSITION_INT.alt and home/parked
  // alt + tracker height), so the geoid offset cancels out.
  EnuFix ef;
  ef.pos = geo_to_enu(org, GeoPoint{fix_.lat_deg, fix_.lon_deg, fix_.alt_amsl_m});
  ef.ve_mps = fix_.ve_mps;
  ef.vn_mps = fix_.vn_mps;
  ef.vu_mps = -fix_.vd_mps;
  ef.t_ms = fix_.t_ms;

  const Prediction pr =
      params_.turn_predict
          ? predict_turn(ef, turn_, now_ms, params_.latency_ms, params_.deadreckon_max_ms)
          : predict(ef, now_ms, params_.latency_ms, params_.deadreckon_max_ms);
  out.state = pr.state;
  out.age_ms = pr.age_ms;
  out.pointing = enu_to_pointing(pr.pos, params_.min_dist_m, last_az_deg_, last_el_deg_);
  if (pr.state == PredictState::kHold) {
    // Fix too old: stay where we are (distance still shows the last fix).
    out.pointing.az_deg = last_az_deg_;
    out.pointing.el_deg = last_el_deg_;
    out.pointing.valid = false;
  } else if (out.pointing.valid) {
    last_az_deg_ = out.pointing.az_deg;
    last_el_deg_ = out.pointing.el_deg;
  }
  return out;
}

}  // namespace trk
