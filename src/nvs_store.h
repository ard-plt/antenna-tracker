// KvStore on the ESP32's NVS flash (Arduino Preferences), namespace "tracker".
#pragma once

#include <Preferences.h>

#include "settings.h"

class NvsStore : public trk::KvStore {
 public:
  bool begin() { return prefs_.begin("tracker", false); }
  bool get(const char* key, double* value) override {
    if (!prefs_.isKey(key)) return false;
    *value = prefs_.getDouble(key, 0.0);
    return true;
  }
  bool put(const char* key, double value) override {
    return prefs_.putDouble(key, value) == sizeof(double);
  }
  bool clear() override { return prefs_.clear(); }

 private:
  Preferences prefs_;
};
