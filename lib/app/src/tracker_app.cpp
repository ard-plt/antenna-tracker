#include "tracker_app.h"

#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace trk {
namespace {

const char* track_state_name(const TrackOutput& o) {
  return o.state == PredictState::kHold ? "HOLD" : o.pointing.valid ? "TRACK" : "NEAR";
}

}  // namespace

TrackerApp::TrackerApp(StepperIf& pan, StepperIf& tilt, KvStore& store, LineSink& out,
                       const AppConfig& cfg, const Settings& defaults)
    : cfg_(cfg),
      store_(store),
      out_(out),
      defaults_(defaults),
      s_(defaults),
      saved_(defaults),
      tracker_(TrackerParams{defaults.min_dist_m, static_cast<uint32_t>(defaults.latency_ms),
                             static_cast<uint32_t>(defaults.deadreckon_ms), defaults.tracker_h_m,
                             cfg.target_sysid}),
      ctl_(pan, tilt, cfg.ctl, out),
      bat_(cfg.battery) {
  sim_vbat_v = cfg.sim_vbat_v;
}

void TrackerApp::say(const char* fmt, ...) {
  char buf[112];
  va_list ap;
  va_start(ap, fmt);
  std::vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  out_.line(buf);
}

void TrackerApp::begin(uint32_t now_ms) {
  const int n = settings_load(s_, store_);
  if (settings_check(s_) != nullptr) {
    say("WARN saved settings inconsistent (%s), using defaults", settings_check(s_));
    s_ = defaults_;
  }
  saved_ = s_;
  apply();
  say("INFO %d saved settings loaded%s", n, n == 0 ? " (defaults from config.h)" : "");
  if (s_.trk_set > 0.5) {
    say("INFO tracker position %.7f %.7f %.1f (saved)", s_.trk_lat, s_.trk_lon, s_.trk_alt);
  }
  last_aim_ms_ = last_trk_ms_ = last_st_ms_ = now_ms;
}

void TrackerApp::apply() {
  tracker_.set_params(TrackerParams{s_.min_dist_m, static_cast<uint32_t>(s_.latency_ms),
                                    static_cast<uint32_t>(s_.deadreckon_ms), s_.tracker_h_m,
                                    cfg_.target_sysid});
  if (s_.trk_set > 0.5) {
    tracker_.set_manual_origin(s_.trk_lat, s_.trk_lon, s_.trk_alt);
  } else {
    tracker_.clear_manual_origin();
  }

  CtlParams p = cfg_.ctl;
  p.pan.max_speed_deg_s = s_.pan_speed;
  p.pan.accel_deg_s2 = s_.pan_accel;
  p.tilt.max_speed_deg_s = s_.tilt_speed;
  p.tilt.accel_deg_s2 = s_.tilt_accel;
  p.pan_home.hall_deg = -s_.pan_hall_off;  // pan zero = hall edge + offset
  p.tilt_home.hall_deg = -s_.tilt_hall_off;
  p.drift_warn_deg = s_.drift_warn;
  p.drift_fault_deg = s_.drift_fault;
  p.overhead_el_deg = s_.overhead_el;
  ctl_.set_params(p);
  ctl_.set_north(s_.north_deg);

  BatteryParams b = cfg_.battery;
  b.warn_v = s_.vbat_warn;
  b.cutoff_v = s_.vbat_cut;
  bat_.set_params(b);
}

void TrackerApp::on_mavlink(const mavlink_message_t& msg, uint32_t now_ms) {
  tracker_.on_message(msg, now_ms);
  ++msgs_;
}

void TrackerApp::on_line(const char* line, uint32_t now_ms) {
  handle(parse_command(line), now_ms);
}

void TrackerApp::handle(const Command& c, uint32_t now_ms) {
  if (ctl_.command(c, now_ms, hall_pan_, hall_tilt_)) {
    if (c.type == CmdType::kNorth) s_.north_deg = ctl_.north_deg();
    return;
  }
  switch (c.type) {
    case CmdType::kEmpty:
      return;
    case CmdType::kError:
      say("ERR %s", c.error);
      return;
    case CmdType::kHelp:
      say("cmds: status config home zero stop track goto <az> <el> north <deg>");
      say("      trackerpos <lat> <lon> <alt_amsl> | trackerpos clear");
      say("      set <key> <value> save defaults   (`config` lists the keys)");
      return;
    case CmdType::kStatus:
      print_status(now_ms);
      return;
    case CmdType::kConfig:
      print_config();
      return;
    case CmdType::kTrackerPos:
      s_.trk_set = 1.0;
      s_.trk_lat = c.args[0];
      s_.trk_lon = c.args[1];
      s_.trk_alt = c.args[2];
      apply();
      say("OK trackerpos %.7f %.7f %.1f (`save` to keep)", c.args[0], c.args[1], c.args[2]);
      return;
    case CmdType::kTrackerPosClear:
      s_.trk_set = 0.0;
      apply();
      say("OK trackerpos cleared, using HOME_POSITION / parked spot (`save` to keep)");
      return;
    case CmdType::kSet:
      handle_set(c);
      return;
    case CmdType::kSave: {
      const char* bad = settings_check(s_);
      if (bad != nullptr) {
        say("ERR not saved: %s", bad);
        return;
      }
      if (!settings_save(s_, store_)) {
        say("ERR flash write failed");
        return;
      }
      saved_ = s_;
      say("OK saved");
      return;
    }
    case CmdType::kDefaults:
      if (ctl_.mode() == Mode::kHoming) {
        say("ERR busy homing");
        return;
      }
      s_ = defaults_;
      apply();
      say("OK defaults loaded (not saved: `save` to keep)");
      return;
    default:
      say("ERR not implemented");
      return;
  }
}

void TrackerApp::handle_set(const Command& c) {
  if (cfg_.simulated) {
    if (std::strcmp(c.key, "slip_pan") == 0 || std::strcmp(c.key, "slip_tilt") == 0) {
      (c.key[5] == 'p' ? sim_slip_pan_deg : sim_slip_tilt_deg) += c.args[0];
      say("OK sim: %s axis slips %+.1f deg", c.key + 5, c.args[0]);
      return;
    }
    if (std::strcmp(c.key, "vbat") == 0) {
      sim_vbat_v = c.args[0];
      say("OK sim: battery %.2f V", c.args[0]);
      return;
    }
  }
  if (ctl_.mode() == Mode::kHoming) {
    say("ERR busy homing");
    return;
  }
  Settings next = s_;
  switch (settings_set(next, c.key, c.args[0])) {
    case SetResult::kUnknownKey:
      say("ERR set: unknown key %s (`config` lists them)", c.key);
      return;
    case SetResult::kOutOfRange: {
      const SettingDef* d = find_setting(c.key);
      say("ERR set: %s must be %g..%g %s", c.key, d->min, d->max, d->unit);
      return;
    }
    case SetResult::kOk:
      break;
  }
  const char* bad = settings_check(next);
  if (bad != nullptr) {
    say("ERR set: %s", bad);
    return;
  }
  s_ = next;
  apply();
  const bool at_home = std::strstr(c.key, "hall_off") != nullptr;
  say("OK %s=%g%s", c.key, c.args[0], at_home ? " (applies at the next `home`)" : "");
}

void TrackerApp::print_config() {
  size_t n = 0;
  const SettingDef* t = settings_table(&n);
  for (size_t i = 0; i < n; ++i) {
    const double v = s_.*(t[i].field);
    const double d = defaults_.*(t[i].field);
    say("CFG %-13s %12.7g %-7s%s", t[i].key, v, t[i].unit, v != d ? " (changed)" : "");
  }
  say("CFG %s", unsaved() ? "unsaved changes: `save` to keep them" : "all saved");
}

void TrackerApp::print_status(uint32_t now_ms) {
  const Mode m = ctl_.mode();
  say("STATUS mode=%s homed=%d drivers=%s%s%s", mode_name(m), ctl_.homed() ? 1 : 0,
      ctl_.drivers_enabled() ? "on" : "off", m == Mode::kFault ? " fault=" : "",
      m == Mode::kFault ? ctl_.fault_reason() : "");
  say("STATUS head pan=%.2f tilt=%.2f az=%.2f north=%.1f overhead=%d", ctl_.pan_deg(),
      ctl_.tilt_deg(), az_for_print(ctl_.head_az_deg(), 0.01), ctl_.north_deg(),
      ctl_.overhead() ? 1 : 0);
  GeoPoint org{};
  OriginSource src = OriginSource::kNone;
  if (tracker_.origin(&org, &src)) {
    say("STATUS tracker src=%s %.7f %.7f %.1f m", origin_source_name(src), org.lat_deg,
        org.lon_deg, org.alt_m);
  } else {
    say("STATUS tracker src=none (needs HOME_POSITION, a parked fix or `trackerpos`)");
  }
  const bool hb = tracker_.have_heartbeat() && now_ms - tracker_.last_heartbeat_ms() < 3000;
  say("STATUS aircraft sys=%u hb=%d armed=%d fix=%d age_ms=%lu", tracker_.vehicle_sysid(),
      hb ? 1 : 0, tracker_.armed() ? 1 : 0, track_.have_fix ? 1 : 0,
      static_cast<unsigned long>(track_.age_ms));
  if (track_.have_fix && track_.origin != OriginSource::kNone) {
    say("STATUS target az=%.1f el=%.1f d=%.0f st=%s", az_for_print(track_.pointing.az_deg, 0.1),
        track_.pointing.el_deg, track_.pointing.slant_m, track_state_name(track_));
  }
  say("STATUS battery %.2f V %s, hall pan=%d tilt=%d%s, settings %s", bat_.volts(),
      bat_state_name(bat_.state()), hall_pan_ ? 1 : 0, hall_tilt_ ? 1 : 0,
      cfg_.simulated ? " (SIMULATED)" : "", unsaved() ? "UNSAVED" : "saved");
}

void TrackerApp::print_trk() {
  const TrackOutput& o = track_;
  if (!o.have_fix || o.origin == OriginSource::kNone) {
    say("TRK wait fix=%d src=%s sys=%u mode=%s", o.have_fix ? 1 : 0,
        origin_source_name(o.origin), tracker_.vehicle_sysid(), mode_name(ctl_.mode()));
    return;
  }
  char head[64] = "";
  if (ctl_.homed()) {
    std::snprintf(head, sizeof(head), " pan=%.1f head_az=%.1f head_el=%.1f", ctl_.pan_deg(),
                  az_for_print(ctl_.head_az_deg(), 0.1), ctl_.tilt_deg());
  }
  say("TRK az=%.1f el=%.1f d=%.0f age=%lu src=%s st=%s mode=%s%s",
      az_for_print(o.pointing.az_deg, 0.1), o.pointing.el_deg, o.pointing.slant_m,
      static_cast<unsigned long>(o.age_ms), origin_source_name(o.origin), track_state_name(o),
      mode_name(ctl_.mode()), head);
}

void TrackerApp::print_st(uint32_t now_ms) {
  const uint32_t dt = now_ms - last_st_ms_;
  const unsigned long loop_hz = dt ? loops_ * 1000ul / dt : 0;
  const unsigned long msg_hz = dt ? msgs_ * 1000ul / dt : 0;
  const bool hb = tracker_.have_heartbeat() && now_ms - tracker_.last_heartbeat_ms() < 3000;
  // Keep it short: the laptop side shares this port with MAVLink.
  say("ST mode=%s up_s=%lu loop_hz=%lu msg_hz=%lu hb=%d arm=%d crc_err=%lu en=%d pan=%.1f "
      "tilt=%.1f bat=%.1f%s%s%s%s",
      mode_name(ctl_.mode()), static_cast<unsigned long>(now_ms / 1000), loop_hz, msg_hz,
      hb ? 1 : 0, tracker_.armed() ? 1 : 0, static_cast<unsigned long>(crc_errors_),
      ctl_.drivers_enabled() ? 1 : 0, ctl_.pan_deg(), ctl_.tilt_deg(), bat_.volts(),
      bat_.state() == BatState::kOk ? "" : " ", bat_.state() == BatState::kOk ? "" : bat_state_name(bat_.state()),
      unsaved() ? " unsaved" : "", cfg_.simulated ? " SIM" : "");
  last_st_ms_ = now_ms;
  loops_ = 0;
  msgs_ = 0;
}

void TrackerApp::battery_update(double vbat_v, uint32_t now_ms) {
  const double raw = (cfg_.simulated ? sim_vbat_v : vbat_v * s_.vbat_cal);
  const BatState st = bat_.update(raw, now_ms);
  if (st == last_bat_) return;
  const BatState prev = last_bat_;
  last_bat_ = st;
  switch (st) {
    case BatState::kNoPack:
      if (ctl_.drivers_enabled() && (prev == BatState::kOk || prev == BatState::kLow)) {
        ctl_.fault("battery disconnected");
      } else {
        say("INFO no battery pack (USB power only): motors have no supply");
      }
      ctl_.set_inhibit(nullptr);
      return;
    case BatState::kLow:
      say("WARN battery low %.2f V (cutoff %.1f V)", bat_.volts(), s_.vbat_cut);
      return;
    case BatState::kCutoff: {
      static char reason[40];
      std::snprintf(reason, sizeof(reason), "battery cutoff %.2f V", bat_.volts());
      ctl_.set_inhibit("battery below cutoff, charge or swap it");
      if (ctl_.mode() != Mode::kFault || ctl_.drivers_enabled()) ctl_.fault(reason);
      return;
    }
    case BatState::kOk:
      ctl_.set_inhibit(nullptr);
      if (prev != BatState::kUnknown) say("INFO battery ok %.2f V", bat_.volts());
      return;
    case BatState::kUnknown:
      return;
  }
}

void TrackerApp::update(uint32_t now_ms, bool hall_pan, bool hall_tilt, double vbat_v) {
  ++loops_;
  hall_pan_ = hall_pan;
  hall_tilt_ = hall_tilt;
  battery_update(vbat_v, now_ms);
  if (now_ms - last_aim_ms_ >= cfg_.aim_period_ms) {
    last_aim_ms_ = now_ms;
    track_ = tracker_.update(now_ms);
    const bool ok = track_.have_fix && track_.origin != OriginSource::kNone &&
                    track_.state != PredictState::kHold && track_.pointing.valid;
    const TargetFix& f = tracker_.fix();
    aim_ = Aim{ok, track_.pointing.az_deg, track_.pointing.el_deg, f.vn_mps, f.ve_mps,
               track_.pointing.horiz_m};
  }
  ctl_.update(now_ms, hall_pan, hall_tilt, aim_);
  if (now_ms - last_trk_ms_ >= cfg_.trk_period_ms) {
    last_trk_ms_ = now_ms;
    print_trk();
  }
  if (now_ms - last_st_ms_ >= cfg_.status_period_ms) print_st(now_ms);
}

}  // namespace trk
