// StepperIf on top of FastAccelStepper (ESP32 only).
// Works with nothing wired to the pins: the step pulses just go nowhere.
// Every call is safe before attach() (or if it failed): it does nothing.
#pragma once

#include <FastAccelStepper.h>

#include "stepper_if.h"

class FasStepper : public trk::StepperIf {
 public:
  bool attach(FastAccelStepperEngine& engine, int step_pin, int dir_pin,
              uint16_t dir_delay_us) {
    s_ = engine.stepperConnectToPin(static_cast<uint8_t>(step_pin));
    if (s_ == nullptr) return false;
    s_->setDirectionPin(static_cast<uint8_t>(dir_pin), true, dir_delay_us);
    return true;
  }

  void set_speed_hz(uint32_t hz) override {
    if (s_) s_->setSpeedInHz(hz > 0 ? hz : 1);
  }
  void set_accel(uint32_t a) override {
    if (s_) s_->setAcceleration(static_cast<int32_t>(a > 0 ? a : 1));
  }

  void move_to(int32_t pos) override {
    if (!s_) return;
    // FastAccelStepper silently ignores a moveTo that would reverse a running
    // move. Brake first; service() sends the new target once stopped.
    if (pending_ || (s_->isRunning() && reverses(pos))) {
      if (!pending_) s_->stopMove();
      pending_ = true;
      pending_pos_ = pos;
      return;
    }
    s_->moveTo(pos);
  }

  void stop() override {
    pending_ = false;
    if (s_) s_->stopMove();
  }
  void force_stop() override {
    pending_ = false;
    if (s_) s_->forceStop();
  }
  int32_t position() const override { return s_ ? s_->getCurrentPosition() : 0; }
  bool running() const override { return pending_ || (s_ && s_->isRunning()); }

  void service() override {
    if (s_ && pending_ && !s_->isRunning()) {
      pending_ = false;
      s_->moveTo(pending_pos_);
    }
  }

 private:
  bool reverses(int32_t pos) const {
    const int32_t v = s_->getCurrentSpeedInMilliHz();
    const int32_t d = pos - s_->getCurrentPosition();
    return (v > 0 && d < 0) || (v < 0 && d > 0);
  }

  FastAccelStepper* s_ = nullptr;
  bool pending_ = false;
  int32_t pending_pos_ = 0;
};
