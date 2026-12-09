// Hall homing for one axis, non-blocking:
//   1. seek: move until the hall is active (one way, or zig-zag around the start)
//   2. back off against approach_dir until the hall has been clear for backoff_deg
//   3. slow approach in approach_dir; at the rising hall edge the axis angle
//      becomes hall_deg (= -HALL_OFFSET_DEG, so pan zero = hall edge + offset)
// Always finishing with the same slow approach makes the edge repeatable.
//
// The hall only tells WHERE in a turn the axis is, not which turn. Pan homing
// assumes the head is within +/-180 deg of zero (seek_max_deg) at power-on.
#pragma once

#include <stdint.h>

#include "axis.h"

namespace trk {

struct HomingParams {
  int seek_dir;            // +1 / -1: search that way only; 0: zig-zag around the start
  double seek_first_deg;   // zig-zag: first swing, doubled every round
  double seek_max_deg;     // never further than this from the start position
  double seek_speed_deg_s;
  double slow_speed_deg_s;
  int approach_dir;        // final slow approach direction (+1 / -1)
  double backoff_deg;      // how far clear of the band before the slow approach
  double leg_max_deg;      // backoff / slow approach give up after this much travel
  double hall_deg;         // axis angle of the reference edge
  uint32_t timeout_ms;
};

enum class HomingStatus { kRunning, kDone, kFailed };

class Homing {
 public:
  explicit Homing(const HomingParams& p) : p_(p) {}
  void start(Axis& axis, bool hall, uint32_t now_ms);
  HomingStatus update(Axis& axis, bool hall, uint32_t now_ms);
  void cancel() { phase_ = Phase::kIdle; }
  const char* error() const { return error_; }
  const HomingParams& params() const { return p_; }

 private:
  enum class Phase { kIdle, kSeek, kSeekStop, kBackoff, kBackoffStop, kApproach, kFinalStop, kDone, kFailed };
  HomingStatus fail(Axis& axis, const char* why);
  bool start_leg(Axis& axis);  // false when the search is used up
  void start_backoff(Axis& axis);

  HomingParams p_;
  Phase phase_ = Phase::kIdle;
  const char* error_ = "";
  uint32_t t0_ms_ = 0;
  double start_deg_ = 0.0;
  int leg_ = 0;
  bool clear_seen_ = false;
  double clear_deg_ = 0.0;
  bool last_hall_ = false;
};

// Drift check: each time the axis crosses the hall edge in approach_dir while
// tracking, compare where the axis thinks it is with hall_deg (+k*360).
struct DriftParams {
  int approach_dir;
  double hall_deg;
  double warn_deg;   // above this: correct the axis angle and log it
  double fault_deg;  // above this: something slipped badly -> FAULT
};

struct DriftEvent {
  enum class Kind { kNone, kOk, kCorrected, kFault };
  Kind kind;
  double err_deg;  // measured - expected
};

class DriftCheck {
 public:
  explicit DriftCheck(const DriftParams& p) : p_(p) {}
  void set_params(const DriftParams& p) { p_ = p; }
  void reset(const Axis& axis, bool hall);
  DriftEvent update(Axis& axis, bool hall);

 private:
  DriftParams p_;
  bool last_hall_ = false;
  double last_deg_ = 0.0;
};

}  // namespace trk
