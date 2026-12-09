// 3S pack monitor: averaged voltage -> OK / LOW / CUTOFF, plus NOPACK when the
// reading is near 0 V (board on USB only, pack unplugged). Arduino-free.
//
//   v < nopack_v                      -> kNoPack (immediately)
//   v < cutoff_v for cutoff_hold_ms   -> kCutoff, latched until v > warn_v
//   v < warn_v                        -> kLow, back to kOk above warn_v + hyst_v
#pragma once

#include <stdint.h>

namespace trk {

struct BatteryParams {
  double warn_v;
  double cutoff_v;
  double nopack_v;         // below this there is no pack, just USB
  double hyst_v;
  uint32_t cutoff_hold_ms; // a short dip (motor start) is not a cutoff
  uint32_t tau_ms;         // averaging time constant
};

enum class BatState { kUnknown, kNoPack, kOk, kLow, kCutoff };
const char* bat_state_name(BatState s);

class Battery {
 public:
  explicit Battery(const BatteryParams& p) : p_(p) {}
  void set_params(const BatteryParams& p) { p_ = p; }
  BatState update(double volts, uint32_t now_ms);
  BatState state() const { return state_; }
  double volts() const { return v_; }

 private:
  BatteryParams p_;
  BatState state_ = BatState::kUnknown;
  bool have_ = false;
  double v_ = 0.0;
  uint32_t last_ms_ = 0;
  bool below_cut_ = false;
  uint32_t below_cut_since_ = 0;
};

}  // namespace trk
