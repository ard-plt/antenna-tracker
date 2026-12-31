// Turn-aware prediction: a small Kalman filter that learns the aircraft's turn
// rate from its velocity messages, so dead reckoning follows the turn instead of
// leaving it in a straight line.
//
// State: velocity east, velocity north, turn rate (clockwise positive). Position
// is not filtered: the autopilot's EKF already did that, so the last fix stays the
// starting point. Height keeps the plain constant climb rate.
#pragma once

#include <stdint.h>

#include "predict.h"

namespace trk {

class TurnFilter {
 public:
  void reset() { ready_ = false; }

  // One velocity measurement. boot_ms is the sender's clock (free of link jitter);
  // rx_ms is ours, used when the sender's clock stands still. The filter starts
  // over (no turn) when the two disagree (reboot, other radio source), after a
  // long gap and when the velocity jumps by more than an aircraft can.
  void update(double ve_mps, double vn_mps, uint32_t boot_ms, uint32_t rx_ms);

  bool ready() const { return ready_; }
  double ve_mps() const { return ve_; }
  double vn_mps() const { return vn_; }
  double turn_rate_rad_s() const { return w_; }  // 0 when too slow to tell

 private:
  void start(double ve_mps, double vn_mps);

  bool ready_ = false;
  uint32_t boot_ms_ = 0, rx_ms_ = 0;
  double ve_ = 0.0, vn_ = 0.0, w_ = 0.0;
  double p_[3][3] = {};  // covariance of (ve, vn, w)
};

// Like predict(), but flies the horizontal velocity along the filter's turn. The
// turn rate fades with a 6 s time constant: turns end. Same HOLD rule. Without a
// ready filter this is predict().
Prediction predict_turn(const EnuFix& fix, const TurnFilter& filter, uint32_t now_ms,
                        uint32_t latency_ms, uint32_t deadreckon_max_ms);

}  // namespace trk
