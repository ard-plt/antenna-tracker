// One open-loop axis in degrees on top of a StepperIf in steps.
// The axis angle is the motor position plus an offset that homing, `zero` and the
// drift check set; the motor's own step counter is never rewritten.
#pragma once

#include <stdint.h>

#include "stepper_if.h"

namespace trk {

struct AxisParams {
  double steps_per_deg;
  double min_deg, max_deg;   // soft limits for goto_deg
  double max_speed_deg_s;
  double accel_deg_s2;
};

class Axis {
 public:
  Axis(StepperIf& s, const AxisParams& p) : s_(s), p_(p) {}

  const AxisParams& params() const { return p_; }
  void set_params(const AxisParams& p) { p_ = p; }  // speed/accel apply to the next move
  double position_deg() const;
  double target_deg() const { return target_deg_; }
  bool running() const { return s_.running(); }

  // Move at full speed to deg, clamped to the soft limits. Returns the target used.
  double goto_deg(double deg);
  // Relative move that ignores the soft limits (homing only).
  void move_by_deg(double delta_deg, double speed_deg_s);
  void stop() { s_.stop(); }
  void force_stop() { s_.force_stop(); }

  // Say "the axis is at deg now" without moving. A goto in progress keeps its
  // target angle (the motor target is recomputed).
  void set_position_deg(double deg);

 private:
  int32_t motor_steps(double deg) const;
  StepperIf& s_;
  AxisParams p_;
  int32_t offset_steps_ = 0;
  double target_deg_ = 0.0;
  bool goto_active_ = false;
};

}  // namespace trk
