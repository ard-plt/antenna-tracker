#include "battery.h"

namespace trk {

const char* bat_state_name(BatState s) {
  switch (s) {
    case BatState::kUnknown: return "?";
    case BatState::kNoPack: return "usb";
    case BatState::kOk: return "ok";
    case BatState::kLow: return "LOW";
    case BatState::kCutoff: return "CUTOFF";
  }
  return "?";
}

BatState Battery::update(double volts, uint32_t now_ms) {
  if (!have_) {
    v_ = volts;
    have_ = true;
  } else {
    const double dt = static_cast<double>(now_ms - last_ms_);
    v_ += (volts - v_) * dt / (p_.tau_ms + dt);
  }
  last_ms_ = now_ms;

  // A pack being plugged in or pulled out shows up at once in the raw reading.
  if (volts < p_.nopack_v) {
    v_ = volts;
    below_cut_ = false;
    state_ = BatState::kNoPack;
    return state_;
  }
  if (state_ == BatState::kNoPack || state_ == BatState::kUnknown) {
    v_ = volts;  // just plugged in: no slow ramp up from 0 V
    state_ = BatState::kOk;
  }

  if (v_ < p_.cutoff_v) {
    if (!below_cut_) {
      below_cut_ = true;
      below_cut_since_ = now_ms;
    }
    if (now_ms - below_cut_since_ >= p_.cutoff_hold_ms) state_ = BatState::kCutoff;
  } else {
    below_cut_ = false;
  }

  if (state_ == BatState::kCutoff) {
    if (v_ > p_.warn_v) state_ = BatState::kOk;  // recharged / swapped while on
    return state_;
  }
  if (v_ < p_.warn_v) {
    state_ = BatState::kLow;
  } else if (state_ == BatState::kLow && v_ > p_.warn_v + p_.hyst_v) {
    state_ = BatState::kOk;
  }
  return state_;
}

}  // namespace trk
