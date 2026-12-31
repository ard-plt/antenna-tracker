#include "axis.h"

#include <cmath>

namespace trk {

void Axis::set_params(const AxisParams& p) {
  if (p.reversed == p_.reversed) {  // leave the offset alone: the motor may be stepping between two reads
    p_ = p;
    return;
  }
  const int32_t steps = count() + offset_steps_;
  p_ = p;
  offset_steps_ = steps - count();
}

double Axis::position_deg() const {
  return static_cast<double>(count() + offset_steps_) / p_.steps_per_deg;
}

int32_t Axis::motor_steps(double deg) const {
  return static_cast<int32_t>(std::lround(deg * p_.steps_per_deg)) - offset_steps_;
}

double Axis::goto_deg(double deg) {
  if (deg < p_.min_deg) deg = p_.min_deg;
  if (deg > p_.max_deg) deg = p_.max_deg;
  target_deg_ = deg;
  goto_active_ = true;
  s_.set_speed_hz(static_cast<uint32_t>(std::lround(p_.max_speed_deg_s * p_.steps_per_deg)));
  s_.set_accel(static_cast<uint32_t>(std::lround(p_.accel_deg_s2 * p_.steps_per_deg)));
  send(motor_steps(deg));
  return deg;
}

void Axis::move_by_deg(double delta_deg, double speed_deg_s) {
  goto_active_ = false;
  target_deg_ = position_deg() + delta_deg;
  s_.set_speed_hz(static_cast<uint32_t>(std::lround(std::fabs(speed_deg_s) * p_.steps_per_deg)));
  s_.set_accel(static_cast<uint32_t>(std::lround(p_.accel_deg_s2 * p_.steps_per_deg)));
  send(count() + static_cast<int32_t>(std::lround(delta_deg * p_.steps_per_deg)));
}

void Axis::set_position_deg(double deg) {
  offset_steps_ = static_cast<int32_t>(std::lround(deg * p_.steps_per_deg)) - count();
  if (goto_active_ && s_.running()) send(motor_steps(target_deg_));
}

}  // namespace trk
