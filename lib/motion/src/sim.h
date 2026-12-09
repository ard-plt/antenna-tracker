// Stand-ins for the hardware: a stepper with speed and acceleration limits, and a
// hall sensor that sees a magnet band at a fixed true angle. Used by the unit
// tests, the host harness (`program feed`) and the ESP32 HALL_SIM build.
#pragma once

#include "stepper_if.h"

namespace trk {

// Trapezoid motion like FastAccelStepper: accelerate, cruise, brake to land on target.
class SimStepper : public StepperIf {
 public:
  void set_speed_hz(uint32_t hz) override { max_v_ = hz > 0 ? hz : 1; }
  void set_accel(uint32_t a) override { accel_ = a > 0 ? a : 1; }
  void move_to(int32_t pos) override { target_ = pos; }
  void stop() override;
  void force_stop() override;
  int32_t position() const override;
  bool running() const override { return v_ != 0.0 || pos_ != target_; }

  // Move the simulated motor forward in time.
  void advance(double dt_s);
  double velocity() const { return v_; }    // steps/s
  double exact_position() const { return pos_; }

 private:
  void step(double h);
  double pos_ = 0.0;
  double v_ = 0.0;
  double target_ = 0.0;
  double max_v_ = 1000.0;
  double accel_ = 1000.0;
};

// Hall sensor on an axis. Angles are TRUE mechanical angles (what the axis
// really is at, which the firmware does not know until it has homed).
struct SimHall {
  double edge_deg;   // the edge met when moving in approach_dir (the homing reference)
  double width_deg;  // magnet band, lies past the edge in approach_dir
  int approach_dir;  // +1 or -1
  bool active(double true_deg) const;  // the band repeats every 360 deg (pan)
};

// One simulated axis: motor + where it really started + lost steps.
struct SimAxis {
  SimStepper motor;
  SimHall hall;
  double steps_per_deg;
  double start_true_deg;  // true angle at power-on
  double slip_deg;        // added by the `set slip_*` command to fake lost steps
  double true_deg() const {
    return motor.exact_position() / steps_per_deg + start_true_deg + slip_deg;
  }
  bool hall_active() const { return hall.active(true_deg()); }
};

}  // namespace trk
