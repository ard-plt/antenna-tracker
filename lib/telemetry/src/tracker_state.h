// Everything between "MAVLink message arrived" and "point here":
// picks the aircraft to follow, keeps its last fix, finds the tracker
// position and computes az/el with lead prediction. No Arduino, no motors.
#pragma once

#include <stdint.h>

#include "mavlink_include.h"
#include "tracker_math.h"

namespace trk {

struct TrackerParams {
  double min_dist_m;            // closer than this -> hold last az/el
  uint32_t latency_ms;          // lead added on top of fix age
  uint32_t deadreckon_max_ms;   // older fix -> HOLD
  double tracker_height_m;      // antenna height above the aircraft's home / parked spot
  uint8_t target_sysid;         // 0 = lock to the first vehicle HEARTBEAT seen
  bool turn_predict;            // true: follow turns (turn_filter.h), false: straight line
};

// Position of the aircraft as reported by GLOBAL_POSITION_INT.
struct TargetFix {
  double lat_deg;
  double lon_deg;
  double alt_amsl_m;
  double rel_alt_m;   // above home
  double vn_mps, ve_mps, vd_mps;
  uint32_t t_ms;      // local time the fix arrived
};

enum class OriginSource : uint8_t {
  kNone,      // no tracker position yet
  kParked,    // aircraft position while disarmed (tracker sits beside take-off point)
  kHome,      // HOME_POSITION from the autopilot
  kManual,    // `trackerpos` command
};

const char* origin_source_name(OriginSource s);

struct TrackOutput {
  bool have_fix;
  OriginSource origin;
  PredictState state;   // only meaningful when have_fix && origin != kNone
  Pointing pointing;    // az/el/dist of the predicted position
  uint32_t age_ms;      // age of the last fix
};

class TrackerState {
 public:
  explicit TrackerState(const TrackerParams& p);

  // Feed every MAVLink message. Messages from other systems are ignored.
  void on_message(const mavlink_message_t& msg, uint32_t now_ms);

  // Manual tracker position (AMSL altitude of the antenna). Wins over the rest.
  void set_manual_origin(double lat_deg, double lon_deg, double alt_amsl_m);
  void clear_manual_origin();

  TrackOutput update(uint32_t now_ms);

  uint8_t vehicle_sysid() const { return sysid_; }
  bool armed() const { return armed_; }
  uint32_t last_heartbeat_ms() const { return last_hb_ms_; }
  bool have_heartbeat() const { return have_hb_; }
  const TargetFix& fix() const { return fix_; }
  bool origin(GeoPoint* out, OriginSource* src) const;
  void set_params(const TrackerParams& p) { params_ = p; }
  const TrackerParams& params() const { return params_; }

 private:
  TrackerParams params_;
  uint8_t sysid_ = 0;
  bool have_hb_ = false;
  uint32_t last_hb_ms_ = 0;
  bool armed_ = false;
  bool have_fix_ = false;
  TargetFix fix_{};
  TurnFilter turn_;      // always fed, so switching it on needs no warm-up
  bool have_home_ = false;
  GeoPoint home_{};      // AMSL
  bool have_parked_ = false;
  GeoPoint parked_{};    // AMSL, last fix while disarmed
  bool have_manual_ = false;
  GeoPoint manual_{};
  double last_az_deg_ = 0.0;
  double last_el_deg_ = 0.0;
};

}  // namespace trk
