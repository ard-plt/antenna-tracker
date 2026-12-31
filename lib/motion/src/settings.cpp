#include "settings.h"

#include <cmath>
#include <cstring>

namespace trk {
namespace {

const SettingDef kDefs[] = {
    {"north", &Settings::north_deg, 0.0, 360.0, "deg"},
    {"trk_set", &Settings::trk_set, 0.0, 1.0, "0/1"},
    {"trk_lat", &Settings::trk_lat, -90.0, 90.0, "deg"},
    {"trk_lon", &Settings::trk_lon, -180.0, 180.0, "deg"},
    {"trk_alt", &Settings::trk_alt, -500.0, 9000.0, "m AMSL"},
    {"tracker_h", &Settings::tracker_h_m, -50.0, 50.0, "m"},
    {"latency", &Settings::latency_ms, 0.0, 2000.0, "ms"},
    {"deadreckon", &Settings::deadreckon_ms, 0.0, 30000.0, "ms"},
    {"turn_pred", &Settings::turn_pred, 0.0, 1.0, "0/1"},
    {"min_dist", &Settings::min_dist_m, 1.0, 500.0, "m"},
    {"overhead_el", &Settings::overhead_el, 45.0, 90.0, "deg"},
    {"pan_speed", &Settings::pan_speed, 1.0, 180.0, "deg/s"},
    {"pan_accel", &Settings::pan_accel, 1.0, 1000.0, "deg/s2"},
    {"tilt_speed", &Settings::tilt_speed, 1.0, 180.0, "deg/s"},
    {"tilt_accel", &Settings::tilt_accel, 1.0, 1000.0, "deg/s2"},
    {"pan_rev", &Settings::pan_rev, 0.0, 1.0, "0/1"},
    {"tilt_rev", &Settings::tilt_rev, 0.0, 1.0, "0/1"},
    {"pan_hall_off", &Settings::pan_hall_off, -180.0, 180.0, "deg"},
    {"tilt_hall_off", &Settings::tilt_hall_off, -45.0, 45.0, "deg"},
    {"drift_warn", &Settings::drift_warn, 0.1, 20.0, "deg"},
    {"drift_fault", &Settings::drift_fault, 0.5, 90.0, "deg"},
    {"vbat_warn", &Settings::vbat_warn, 6.0, 13.0, "V"},
    {"vbat_cut", &Settings::vbat_cut, 6.0, 13.0, "V"},
    {"vbat_cal", &Settings::vbat_cal, 0.5, 1.5, "x"},
    {"flt_wired", &Settings::flt_wired, 0.0, 1.0, "0/1"},
};

bool in_range(const SettingDef& d, double v) {
  // north is [0, 360); the rest are closed ranges.
  if (!std::isfinite(v) || v < d.min) return false;
  return d.field == &Settings::north_deg ? v < d.max : v <= d.max;
}

}  // namespace

const SettingDef* settings_table(size_t* count) {
  *count = sizeof(kDefs) / sizeof(kDefs[0]);
  return kDefs;
}

const SettingDef* find_setting(const char* key) {
  for (const SettingDef& d : kDefs) {
    if (std::strcmp(d.key, key) == 0) return &d;
  }
  return nullptr;
}

SetResult settings_set(Settings& s, const char* key, double value) {
  const SettingDef* d = find_setting(key);
  if (d == nullptr) return SetResult::kUnknownKey;
  if (!in_range(*d, value)) return SetResult::kOutOfRange;
  s.*(d->field) = value;
  return SetResult::kOk;
}

const char* settings_check(const Settings& s) {
  if (s.vbat_cut >= s.vbat_warn) return "vbat_cut must be below vbat_warn";
  if (s.drift_warn >= s.drift_fault) return "drift_warn must be below drift_fault";
  return nullptr;
}

int settings_load(Settings& s, KvStore& store) {
  int n = 0;
  for (const SettingDef& d : kDefs) {
    double v;
    if (store.get(d.key, &v) && in_range(d, v)) {
      s.*(d.field) = v;
      ++n;
    }
  }
  return n;
}

bool settings_save(const Settings& s, KvStore& store) {
  bool ok = true;
  for (const SettingDef& d : kDefs) {
    double old;
    // Skip unchanged values: fewer flash writes.
    if (store.get(d.key, &old) && old == s.*(d.field)) continue;
    ok = store.put(d.key, s.*(d.field)) && ok;
  }
  return ok;
}

bool settings_equal(const Settings& a, const Settings& b) {
  for (const SettingDef& d : kDefs) {
    if (a.*(d.field) != b.*(d.field)) return false;
  }
  return true;
}

bool MemStore::get(const char* key, double* value) {
  for (size_t i = 0; i < n_; ++i) {
    if (std::strcmp(e_[i].key, key) == 0) {
      *value = e_[i].value;
      return true;
    }
  }
  return false;
}

bool MemStore::put(const char* key, double value) {
  if (std::strlen(key) >= sizeof(e_[0].key)) return false;
  ++puts_;
  for (size_t i = 0; i < n_; ++i) {
    if (std::strcmp(e_[i].key, key) == 0) {
      e_[i].value = value;
      return true;
    }
  }
  if (n_ == sizeof(e_) / sizeof(e_[0])) return false;
  std::strcpy(e_[n_].key, key);
  e_[n_].value = value;
  ++n_;
  return true;
}

}  // namespace trk
