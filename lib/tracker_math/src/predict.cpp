#include "predict.h"

namespace trk {

Prediction predict(const EnuFix& fix, uint32_t now_ms, uint32_t latency_ms,
                   uint32_t deadreckon_max_ms) {
  Prediction p;
  // Unsigned subtraction handles the millis() wrap after ~49.7 days.
  p.age_ms = now_ms - fix.t_ms;
  // A fix stamped "in the future" (bad timestamp) shows up as a huge age;
  // treat it as stale rather than extrapolating backwards.
  if (p.age_ms > deadreckon_max_ms) {
    p.pos = fix.pos;
    p.state = PredictState::kHold;
    return p;
  }
  const double lead_s = (static_cast<double>(p.age_ms) + latency_ms) / 1000.0;
  p.pos.e_m = fix.pos.e_m + fix.ve_mps * lead_s;
  p.pos.n_m = fix.pos.n_m + fix.vn_mps * lead_s;
  p.pos.u_m = fix.pos.u_m + fix.vu_mps * lead_s;
  p.state = PredictState::kTrack;
  return p;
}

}  // namespace trk
