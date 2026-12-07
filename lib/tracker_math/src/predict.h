// Lead prediction and dead reckoning from the last position fix.
#pragma once

#include <stdint.h>

#include "geo.h"

namespace trk {

// Last fix, already converted to ENU relative to the tracker.
struct EnuFix {
  Enu pos;
  double ve_mps;  // velocity east
  double vn_mps;  // velocity north
  double vu_mps;  // velocity up (= -vd from MAVLink NED)
  uint32_t t_ms;  // local millis() when the fix was received
};

enum class PredictState {
  kTrack,  // fix fresh enough, pos is the lead-predicted position
  kHold,   // fix older than deadreckon_max_ms, pos is the last fix (do not move)
};

struct Prediction {
  Enu pos;
  PredictState state;
  uint32_t age_ms;  // now - fix time (millis() wrap safe)
};

// Predict where the aircraft is at now_ms + latency_ms:
//   pos = fix.pos + v * (age + latency)
// latency_ms covers the delay between the aircraft measuring its position and
// the tracker receiving it. Once age_ms > deadreckon_max_ms the state is kHold.
Prediction predict(const EnuFix& fix, uint32_t now_ms, uint32_t latency_ms,
                   uint32_t deadreckon_max_ms);

}  // namespace trk
