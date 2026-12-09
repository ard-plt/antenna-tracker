// The few stepper calls the axis code needs. FastAccelStepper implements it on
// the ESP32 (src/fas_stepper.h), SimStepper on the host. Positions in microsteps.
#pragma once

#include <stdint.h>

namespace trk {

class StepperIf {
 public:
  virtual ~StepperIf() = default;
  virtual void set_speed_hz(uint32_t steps_per_s) = 0;
  virtual void set_accel(uint32_t steps_per_s2) = 0;
  virtual void move_to(int32_t pos_steps) = 0;  // non-blocking, may reverse a running move
  virtual void stop() = 0;                      // decelerate to a stop
  virtual void force_stop() = 0;                // stop now, no ramp
  virtual int32_t position() const = 0;
  virtual bool running() const = 0;
  virtual void service() {}                     // called every loop
};

}  // namespace trk
