#include "tracker_ctl.h"

#include <cmath>
#include <cstdarg>
#include <cstdio>

#include "cablewrap.h"

namespace trk {

const char* mode_name(Mode m) {
  switch (m) {
    case Mode::kBoot: return "BOOT";
    case Mode::kUnhomed: return "UNHOMED";
    case Mode::kHoming: return "HOMING";
    case Mode::kIdle: return "IDLE";
    case Mode::kTracking: return "TRACKING";
    case Mode::kHold: return "HOLD";
    case Mode::kFault: return "FAULT";
  }
  return "?";
}

TrackerCtl::TrackerCtl(StepperIf& pan, StepperIf& tilt, const CtlParams& p, LineSink& out)
    : pan_(pan, p.pan),
      tilt_(tilt, p.tilt),
      p_(p),
      out_(out),
      pan_home_(p.pan_home),
      tilt_home_(p.tilt_home),
      pan_drift_(DriftParams{p.pan_home.approach_dir, p.pan_home.hall_deg, p.drift_warn_deg,
                             p.drift_fault_deg}),
      tilt_drift_(DriftParams{p.tilt_home.approach_dir, p.tilt_home.hall_deg, p.drift_warn_deg,
                              p.drift_fault_deg}) {}

void TrackerCtl::set_params(const CtlParams& p) {
  p_ = p;
  pan_.set_params(p.pan);
  tilt_.set_params(p.tilt);
  if (mode_ != Mode::kHoming) {
    pan_home_ = Homing(p.pan_home);
    tilt_home_ = Homing(p.tilt_home);
  }
  pan_drift_.set_params(DriftParams{p.pan_home.approach_dir, p.pan_home.hall_deg,
                                    p.drift_warn_deg, p.drift_fault_deg});
  tilt_drift_.set_params(DriftParams{p.tilt_home.approach_dir, p.tilt_home.hall_deg,
                                     p.drift_warn_deg, p.drift_fault_deg});
  have_cmd_ = false;
}

void TrackerCtl::say(const char* fmt, ...) {
  char buf[112];
  va_list ap;
  va_start(ap, fmt);
  std::vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  out_.line(buf);
}

double TrackerCtl::head_az_deg() const { return pan_to_az_deg(pan_.position_deg(), north_deg_); }

bool TrackerCtl::can_move() const {
  return homed_ && (mode_ == Mode::kIdle || mode_ == Mode::kTracking || mode_ == Mode::kHold);
}

void TrackerCtl::fault(const char* reason) {
  pan_.force_stop();
  tilt_.force_stop();
  pan_home_.cancel();
  tilt_home_.cancel();
  drivers_ = false;
  homed_ = false;
  mode_ = Mode::kFault;
  fault_ = reason;
  say("FAULT %s", reason);
}

bool TrackerCtl::command(const Command& c, uint32_t now_ms, bool hall_pan, bool hall_tilt) {
  switch (c.type) {
    case CmdType::kHome:
      if (inhibit_ != nullptr) {
        say("ERR %s", inhibit_);
        return true;
      }
      if (mode_ == Mode::kHoming) {
        say("ERR already homing");
        return true;
      }
      homed_ = false;
      pan_homed_ = tilt_homed_ = false;
      drivers_ = true;
      pan_home_.start(pan_, hall_pan, now_ms);
      tilt_home_.start(tilt_, hall_tilt, now_ms);
      mode_ = Mode::kHoming;
      say("OK homing");
      return true;

    case CmdType::kZero:
      if (inhibit_ != nullptr) {
        say("ERR %s", inhibit_);
        return true;
      }
      if (mode_ == Mode::kHoming || pan_.running() || tilt_.running()) {
        say("ERR moving, stop first");
        return true;
      }
      // The user has pointed the head at the pan zero mark and levelled it.
      pan_.set_position_deg(0.0);
      tilt_.set_position_deg(0.0);
      homed_ = true;
      drivers_ = true;
      mode_ = Mode::kIdle;
      have_cmd_ = false;
      pan_drift_.reset(pan_, hall_pan);
      tilt_drift_.reset(tilt_, hall_tilt);
      say("OK zero (pan=0 tilt=0 here, north=%.1f)", north_deg_);
      return true;

    case CmdType::kNorth:
      north_deg_ = c.args[0];
      have_cmd_ = false;
      say("OK north %.1f", north_deg_);
      return true;

    case CmdType::kGoto: {
      if (!can_move()) {
        say("ERR not homed (home or zero first)");
        return true;
      }
      mode_ = Mode::kIdle;
      const PanMove m = choose_pan(c.args[0], north_deg_, pan_.target_deg(), p_.pan.max_deg,
                                   p_.pan_unwind_margin_deg);
      const double pan = pan_.goto_deg(m.target_pan_deg);
      const double tilt = tilt_.goto_deg(c.args[1]);
      say("OK goto pan=%.1f tilt=%.1f%s%s", pan, tilt, m.unwinding ? " unwind" : "",
          m.clamped ? " at-limit" : "");
      return true;
    }

    case CmdType::kTrack:
      if (!can_move()) {
        say("ERR not homed (home or zero first)");
        return true;
      }
      mode_ = Mode::kTracking;
      have_cmd_ = false;
      overhead_ = false;
      say("OK track");
      return true;

    case CmdType::kStop:
      if (mode_ == Mode::kHoming) {
        pan_home_.cancel();
        tilt_home_.cancel();
        pan_.stop();
        tilt_.stop();
        drivers_ = false;
        mode_ = Mode::kUnhomed;
        say("OK stop (not homed)");
        return true;
      }
      pan_.stop();
      tilt_.stop();
      if (mode_ == Mode::kTracking || mode_ == Mode::kHold) mode_ = Mode::kIdle;
      say("OK stop");
      return true;

    default:
      return false;
  }
}

void TrackerCtl::drift(DriftCheck& d, Axis& a, bool hall, const char* name) {
  const DriftEvent e = d.update(a, hall);
  switch (e.kind) {
    case DriftEvent::Kind::kNone:
      return;
    case DriftEvent::Kind::kOk:
      say("HALL %s err=%+.2f", name, e.err_deg);
      return;
    case DriftEvent::Kind::kCorrected:
      say("DRIFT %s err=%+.1f corrected", name, e.err_deg);
      return;
    case DriftEvent::Kind::kFault: {
      static char reason[48];
      std::snprintf(reason, sizeof(reason), "%s drift %+.1f deg", name, e.err_deg);
      fault(reason);
      return;
    }
  }
}

void TrackerCtl::aim_at(const Aim& aim) {
  constexpr double kOverheadHystDeg = 3.0;
  constexpr double kDeg = 180.0 / 3.14159265358979323846;
  const double el_deg = aim.el_deg;
  if (p_.overhead_el_deg < 90.0) {
    if (!overhead_ && el_deg >= p_.overhead_el_deg) {
      overhead_ = true;
      // Straight-line closest approach from here: is the pass too close for pan?
      const double e = aim.horiz_m * std::sin(aim.az_deg / kDeg);
      const double n = aim.horiz_m * std::cos(aim.az_deg / kDeg);
      const double v = std::hypot(aim.vn_mps, aim.ve_mps);
      const bool closing = e * aim.ve_mps + n * aim.vn_mps < 0.0;
      const double cross_m = v > 0.0 ? std::fabs(e * aim.vn_mps - n * aim.ve_mps) / v : 0.0;
      const double pan_rad_s = p_.pan.max_speed_deg_s / kDeg;
      overhead_early_ = closing && v >= p_.overhead_min_speed_mps && cross_m < v / (2.0 * pan_rad_s);
      say("INFO overhead pass, closest %.0f m%s", cross_m,
          overhead_early_ ? ": pan turns to the exit side early" : "");
    } else if (overhead_ && el_deg < p_.overhead_el_deg - kOverheadHystDeg) {
      overhead_ = false;
      say("INFO overhead pass done");
    }
  }
  double pan_az = aim.az_deg;
  if (overhead_ && overhead_early_ &&
      std::hypot(aim.vn_mps, aim.ve_mps) >= p_.overhead_min_speed_mps) {
    pan_az = std::atan2(aim.ve_mps, aim.vn_mps) * kDeg;
  }
  const PanMove m = choose_pan(pan_az, north_deg_, pan_.target_deg(), p_.pan.max_deg,
                               p_.pan_unwind_margin_deg);
  double tilt = el_deg;
  if (overhead_) {
    // Pan is d degrees away from the aircraft (it lags near the zenith). The tilt
    // that gets the beam closest is atan2(sin el, cos el * cos d): el when d = 0,
    // straight up once d >= 90.
    const double d = (aim.az_deg - head_az_deg()) / kDeg;
    tilt = std::atan2(std::sin(el_deg / kDeg), std::cos(el_deg / kDeg) * std::cos(d)) * kDeg;
  }
  tilt = clamp_tilt_deg(tilt, p_.tilt.min_deg, p_.tilt.max_deg);
  if (!have_cmd_ || std::fabs(m.target_pan_deg - last_pan_cmd_) > p_.track_deadband_deg) {
    last_pan_cmd_ = pan_.goto_deg(m.target_pan_deg);
    if (m.unwinding) say("INFO unwind pan to %.1f", last_pan_cmd_);
  }
  if (!have_cmd_ || std::fabs(tilt - last_tilt_cmd_) > p_.track_deadband_deg) {
    last_tilt_cmd_ = tilt_.goto_deg(tilt);
  }
  have_cmd_ = true;
}

void TrackerCtl::update(uint32_t now_ms, bool hall_pan, bool hall_tilt, const Aim& aim) {
  if (mode_ == Mode::kHoming) {
    const HomingStatus ps = pan_homed_ ? HomingStatus::kDone : pan_home_.update(pan_, hall_pan, now_ms);
    if (ps == HomingStatus::kFailed) {
      static char reason[48];
      std::snprintf(reason, sizeof(reason), "pan homing: %s", pan_home_.error());
      fault(reason);
      return;
    }
    const HomingStatus ts =
        tilt_homed_ ? HomingStatus::kDone : tilt_home_.update(tilt_, hall_tilt, now_ms);
    if (ts == HomingStatus::kFailed) {
      static char reason[48];
      std::snprintf(reason, sizeof(reason), "tilt homing: %s", tilt_home_.error());
      fault(reason);
      return;
    }
    pan_homed_ = ps == HomingStatus::kDone;
    tilt_homed_ = ts == HomingStatus::kDone;
    if (pan_homed_ && tilt_homed_) {
      homed_ = true;
      mode_ = Mode::kIdle;
      have_cmd_ = false;
      pan_.goto_deg(0.0);  // park
      tilt_.goto_deg(0.0);
      pan_drift_.reset(pan_, hall_pan);
      tilt_drift_.reset(tilt_, hall_tilt);
      say("OK homed, parking at pan=0 tilt=0");
    }
    return;
  }

  if (!can_move()) return;
  drift(pan_drift_, pan_, hall_pan, "pan");
  if (mode_ == Mode::kFault) return;
  drift(tilt_drift_, tilt_, hall_tilt, "tilt");
  if (mode_ == Mode::kFault) return;

  if (mode_ == Mode::kTracking || mode_ == Mode::kHold) {
    if (aim.valid) {
      mode_ = Mode::kTracking;
      aim_at(aim);
    } else {
      mode_ = Mode::kHold;  // keep pointing where we are
    }
  }
}

}  // namespace trk
