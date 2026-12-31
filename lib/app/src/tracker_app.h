// The whole tracker minus the hardware: console commands, settings + flash,
// battery monitor, telemetry -> aim -> TrackerCtl, and the TRK / ST lines.
// The ESP32 (src/main.cpp) and the host harness (src/native/main.cpp) only feed
// it bytes, hall states and a battery voltage, and print what it says.
#pragma once

#include <stdint.h>

#include "battery.h"
#include "mavlink_include.h"
#include "settings.h"
#include "tracker_ctl.h"
#include "tracker_state.h"

namespace trk {

struct AppConfig {
  CtlParams ctl;             // homing etc.; speeds/offsets/drift/overhead come from Settings
  uint8_t target_sysid;
  BatteryParams battery;     // warn/cutoff come from Settings
  uint32_t aim_period_ms;
  uint32_t trk_period_ms;    // TRK line
  uint32_t status_period_ms; // ST line
  bool simulated;            // simulator build: `set slip_pan|slip_tilt|vbat` allowed
  double sim_vbat_v;
  uint32_t flt_hold_ms;      // a DRV8825 FLT pin must stay low this long to count
};

class TrackerApp {
 public:
  TrackerApp(StepperIf& pan, StepperIf& tilt, KvStore& store, LineSink& out,
             const AppConfig& cfg, const Settings& defaults);

  // Load saved settings and apply them. Prints a short boot report.
  void begin(uint32_t now_ms);
  void on_mavlink(const mavlink_message_t& msg, uint32_t now_ms);
  void on_line(const char* line, uint32_t now_ms);
  // Call every loop. vbat_v = measured pack voltage (ignored in simulator builds).
  void update(uint32_t now_ms, bool hall_pan, bool hall_tilt, double vbat_v);
  // Call every loop before update(): true = that DRV8825 pulls its FLT pin low (over
  // temperature, over current, supply too low). Used only when flt_wired is set.
  void set_driver_flt(bool pan_low, bool tilt_low) { flt_pin_[0] = pan_low; flt_pin_[1] = tilt_low; }
  bool driver_fault(int axis) const { return flt_[axis]; }  // 0 = pan, 1 = tilt
  void set_crc_errors(uint32_t n) { crc_errors_ = n; }
  void fault(const char* reason) { ctl_.fault(reason); }

  const TrackerCtl& ctl() const { return ctl_; }
  const TrackerState& tracker() const { return tracker_; }
  const Settings& settings() const { return s_; }
  const TrackOutput& track() const { return track_; }
  const Battery& battery() const { return bat_; }
  bool unsaved() const { return !settings_equal(s_, saved_); }

  // Simulator truth knobs (only changed in simulated builds).
  double sim_slip_pan_deg = 0.0;
  double sim_slip_tilt_deg = 0.0;
  double sim_vbat_v = 0.0;
  bool sim_flt[2] = {false, false};

 private:
  void say(const char* fmt, ...);
  void apply();
  void handle(const Command& c, uint32_t now_ms);
  void handle_set(const Command& c);
  const char* reverse_blocked(const Settings& next) const;  // nullptr = fine
  void print_config();
  void print_status(uint32_t now_ms);
  void print_trk();
  void print_st(uint32_t now_ms);
  void battery_update(double vbat_v, uint32_t now_ms);
  void driver_update(uint32_t now_ms);
  const char* flt_name() const;

  AppConfig cfg_;
  KvStore& store_;
  LineSink& out_;
  Settings defaults_, s_, saved_;
  TrackerState tracker_;
  TrackerCtl ctl_;
  Battery bat_;
  TrackOutput track_{};
  Aim aim_{false, 0.0, 0.0, 0.0, 0.0, 0.0};
  bool hall_pan_ = false, hall_tilt_ = false;
  uint32_t last_aim_ms_ = 0, last_trk_ms_ = 0, last_st_ms_ = 0;
  uint32_t loops_ = 0, msgs_ = 0, crc_errors_ = 0;
  bool flt_pin_[2] = {false, false}, flt_low_[2] = {false, false}, flt_[2] = {false, false};
  uint32_t flt_since_ms_[2] = {0, 0};
  BatState last_bat_ = BatState::kUnknown;
};

}  // namespace trk
