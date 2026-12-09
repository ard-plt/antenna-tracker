#include "homing.h"

#include <cmath>

#include "angles.h"

namespace trk {

void Homing::start(Axis& axis, bool hall, uint32_t now_ms) {
  t0_ms_ = now_ms;
  start_deg_ = axis.position_deg();
  leg_ = 0;
  error_ = "";
  last_hall_ = hall;
  if (hall) {
    // Already on the magnet: skip the search.
    phase_ = Phase::kSeekStop;
    axis.stop();
    return;
  }
  phase_ = Phase::kSeek;
  if (!start_leg(axis)) fail(axis, "hall not found");
}

// Search legs, as end points relative to the start:
//   one-sided: seek_dir * seek_max
//   zig-zag:   +a, -a, +2a, -2a, ... capped at seek_max; ends after the +/-max pair
bool Homing::start_leg(Axis& axis) {
  double target_rel;
  if (p_.seek_dir != 0) {
    if (leg_ > 0) return false;
    target_rel = p_.seek_dir * p_.seek_max_deg;
  } else {
    auto amp = [this](int leg) {
      double a = p_.seek_first_deg > 0.0 ? p_.seek_first_deg : p_.seek_max_deg;
      for (int i = 0; i < leg / 2 && a < p_.seek_max_deg; ++i) a *= 2.0;
      return a < p_.seek_max_deg ? a : p_.seek_max_deg;
    };
    if (leg_ >= 2 && leg_ % 2 == 0 && amp(leg_ - 2) >= p_.seek_max_deg) return false;
    target_rel = (leg_ % 2 == 0 ? 1.0 : -1.0) * amp(leg_);
  }
  ++leg_;
  axis.move_by_deg(start_deg_ + target_rel - axis.position_deg(), p_.seek_speed_deg_s);
  return true;
}

void Homing::start_backoff(Axis& axis) {
  clear_seen_ = false;
  axis.move_by_deg(-p_.approach_dir * p_.leg_max_deg, p_.seek_speed_deg_s);
  phase_ = Phase::kBackoff;
}

HomingStatus Homing::fail(Axis& axis, const char* why) {
  axis.stop();
  error_ = why;
  phase_ = Phase::kFailed;
  return HomingStatus::kFailed;
}

HomingStatus Homing::update(Axis& axis, bool hall, uint32_t now_ms) {
  if (phase_ == Phase::kDone) return HomingStatus::kDone;
  if (phase_ == Phase::kFailed || phase_ == Phase::kIdle) return HomingStatus::kFailed;
  if (now_ms - t0_ms_ > p_.timeout_ms) return fail(axis, "homing timeout");

  const bool rising = hall && !last_hall_;
  last_hall_ = hall;
  const double pos = axis.position_deg();

  switch (phase_) {
    case Phase::kSeek:
      if (hall) {
        axis.stop();
        phase_ = Phase::kSeekStop;
      } else if (!axis.running() && !start_leg(axis)) {
        return fail(axis, "hall not found");
      }
      break;

    case Phase::kSeekStop:
      if (!axis.running()) start_backoff(axis);
      break;

    case Phase::kBackoff:
      if (hall) {
        clear_seen_ = false;
      } else if (!clear_seen_) {
        clear_seen_ = true;
        clear_deg_ = pos;
      }
      if (clear_seen_ && std::fabs(pos - clear_deg_) >= p_.backoff_deg) {
        axis.stop();
        phase_ = Phase::kBackoffStop;
      } else if (!axis.running()) {
        return fail(axis, "hall stuck on");
      }
      break;

    case Phase::kBackoffStop:
      if (!axis.running()) {
        axis.move_by_deg(p_.approach_dir * p_.leg_max_deg, p_.slow_speed_deg_s);
        phase_ = Phase::kApproach;
        last_hall_ = hall;
      }
      break;

    case Phase::kApproach:
      if (rising) {
        axis.set_position_deg(p_.hall_deg);
        axis.stop();
        phase_ = Phase::kFinalStop;
      } else if (!axis.running()) {
        return fail(axis, "hall edge not found");
      }
      break;

    case Phase::kFinalStop:
      if (!axis.running()) {
        phase_ = Phase::kDone;
        return HomingStatus::kDone;
      }
      break;

    default:
      break;
  }
  return HomingStatus::kRunning;
}

void DriftCheck::reset(const Axis& axis, bool hall) {
  last_hall_ = hall;
  last_deg_ = axis.position_deg();
}

DriftEvent DriftCheck::update(Axis& axis, bool hall) {
  DriftEvent ev{DriftEvent::Kind::kNone, 0.0};
  const double pos = axis.position_deg();
  const double moved = pos - last_deg_;
  const bool forward = p_.approach_dir > 0 ? moved > 0.0 : moved < 0.0;
  if (hall && !last_hall_ && forward) {
    // The edge lies between the last two samples: take the middle.
    const double edge = pos - moved / 2.0;
    ev.err_deg = wrap_180(edge - p_.hall_deg);  // the magnet is seen once per turn
    const double e = std::fabs(ev.err_deg);
    if (e > p_.fault_deg) {
      ev.kind = DriftEvent::Kind::kFault;
    } else if (e > p_.warn_deg) {
      ev.kind = DriftEvent::Kind::kCorrected;
      axis.set_position_deg(pos - ev.err_deg);
    } else {
      ev.kind = DriftEvent::Kind::kOk;
    }
  }
  last_hall_ = hall;
  last_deg_ = axis.position_deg();
  return ev;
}

}  // namespace trk
