// Tunables that can change without reflashing: `set <key> <value>`, `config`
// (list), `save` (to flash), `defaults`. Defaults come from include/config.h
// (default_settings() in include/ctl_params.h). Arduino-free; the flash side is
// a KvStore (Preferences/NVS on the ESP32, MemStore on the host).
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace trk {

struct Settings {
  // Pointing
  double north_deg;      // azimuth the pan zero points at (`north`)
  double trk_set;        // 1 = use trk_lat/lon/alt (`trackerpos`), 0 = from the aircraft
  double trk_lat, trk_lon, trk_alt;
  double tracker_h_m;    // antenna height above take-off point
  double latency_ms, deadreckon_ms, min_dist_m;
  double turn_pred;      // 1 = predict along the turn, 0 = straight line
  double overhead_el;    // above this elevation: tilt 90, pan to exit side (90 = off)
  // Motion
  double pan_speed, pan_accel, tilt_speed, tilt_accel;  // deg/s, deg/s^2
  double pan_rev, tilt_rev;    // 1 = this motor turns the other way
  double pan_hall_off, tilt_hall_off;                   // deg, applied at the next `home`
  double drift_warn, drift_fault;                       // deg
  // Battery
  double vbat_warn, vbat_cut;  // V
  double vbat_cal;             // multiplies the ADC reading (calibrate with a multimeter)
  // Drivers
  double flt_wired;            // 1 = the DRV8825 FLT pins are wired and watched
};

struct SettingDef {
  const char* key;  // <= 15 chars (NVS key limit)
  double Settings::*field;
  double min, max;
  const char* unit;
};

const SettingDef* settings_table(size_t* count);
const SettingDef* find_setting(const char* key);

enum class SetResult { kOk, kUnknownKey, kOutOfRange };
SetResult settings_set(Settings& s, const char* key, double value);
// Cross-field sanity (e.g. cutoff below warn). Returns nullptr or the problem.
const char* settings_check(const Settings& s);

class KvStore {
 public:
  virtual ~KvStore() = default;
  virtual bool get(const char* key, double* value) = 0;
  virtual bool put(const char* key, double value) = 0;
  virtual bool clear() = 0;
};

// Missing or out-of-range keys keep the value already in s. Returns keys loaded.
int settings_load(Settings& s, KvStore& store);
bool settings_save(const Settings& s, KvStore& store);
bool settings_equal(const Settings& a, const Settings& b);

// RAM-only store for tests and the host harness.
class MemStore : public KvStore {
 public:
  bool get(const char* key, double* value) override;
  bool put(const char* key, double value) override;
  bool clear() override { n_ = 0; return true; }
  int puts() const { return puts_; }

 private:
  struct Entry { char key[16]; double value; };
  Entry e_[40];
  size_t n_ = 0;
  int puts_ = 0;
};

}  // namespace trk
