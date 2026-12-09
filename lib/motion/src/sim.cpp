#include "sim.h"

#include <cmath>

namespace trk {

void SimStepper::stop() {
  // Brake at the normal deceleration, like FastAccelStepper::stopMove().
  target_ = pos_ + v_ * std::fabs(v_) / (2.0 * accel_);
}

void SimStepper::force_stop() {
  v_ = 0.0;
  target_ = pos_;
}

int32_t SimStepper::position() const { return static_cast<int32_t>(std::lround(pos_)); }

void SimStepper::advance(double dt_s) {
  while (dt_s > 0.0) {
    const double h = dt_s < 1e-3 ? dt_s : 1e-3;
    step(h);
    dt_s -= h;
  }
}

void SimStepper::step(double h) {
  const double err = target_ - pos_;
  const double dv_max = accel_ * h;
  if (std::fabs(err) <= 0.5 && std::fabs(v_) <= 2.0 * dv_max) {
    pos_ = target_;
    v_ = 0.0;
    return;
  }
  // Fastest speed that can still brake to the target, capped at max speed.
  const double dir = err >= 0.0 ? 1.0 : -1.0;
  const double v_brake = std::sqrt(2.0 * accel_ * std::fabs(err));
  const double v_des = dir * (v_brake < max_v_ ? v_brake : max_v_);
  double dv = v_des - v_;
  if (dv > dv_max) dv = dv_max;
  if (dv < -dv_max) dv = -dv_max;
  v_ += dv;
  pos_ += v_ * h;
}

bool SimHall::active(double true_deg) const {
  double d = true_deg - edge_deg;
  d -= 360.0 * std::floor((d + 180.0) / 360.0);  // [-180, 180)
  if (approach_dir > 0) return d >= 0.0 && d < width_deg;
  return d <= 0.0 && d > -width_deg;
}

}  // namespace trk
