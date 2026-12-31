// Settings table + flash round trip, and the battery monitor.
#include <unity.h>

#include <cstring>

#include "battery.h"
#include "settings.h"

using namespace trk;

void setUp() {}
void tearDown() {}

Settings defaults() {
  Settings s{};
  s.north_deg = 0.0;
  s.tracker_h_m = 1.5;
  s.latency_ms = 250.0;
  s.deadreckon_ms = 3000.0;
  s.turn_pred = 1.0;
  s.min_dist_m = 15.0;
  s.overhead_el = 75.0;
  s.pan_speed = 90.0;
  s.pan_accel = 180.0;
  s.tilt_speed = 45.0;
  s.tilt_accel = 90.0;
  s.drift_warn = 1.0;
  s.drift_fault = 10.0;
  s.vbat_warn = 10.2;
  s.vbat_cut = 9.6;
  s.vbat_cal = 1.0;
  return s;
}

void test_table_keys_fit_nvs() {
  size_t n = 0;
  const SettingDef* t = settings_table(&n);
  TEST_ASSERT_TRUE(n >= 20);
  for (size_t i = 0; i < n; ++i) {
    TEST_ASSERT_TRUE_MESSAGE(std::strlen(t[i].key) <= 15, t[i].key);
    TEST_ASSERT_TRUE(find_setting(t[i].key) == &t[i]);
  }
}

void test_set_validates() {
  Settings s = defaults();
  TEST_ASSERT_EQUAL(static_cast<int>(SetResult::kOk), static_cast<int>(settings_set(s, "latency", 400)));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 400.0, s.latency_ms);
  TEST_ASSERT_EQUAL(static_cast<int>(SetResult::kUnknownKey),
                    static_cast<int>(settings_set(s, "nope", 1)));
  TEST_ASSERT_EQUAL(static_cast<int>(SetResult::kOutOfRange),
                    static_cast<int>(settings_set(s, "north", 360.0)));
  TEST_ASSERT_EQUAL(static_cast<int>(SetResult::kOutOfRange),
                    static_cast<int>(settings_set(s, "pan_speed", 0.0)));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 90.0, s.pan_speed);  // unchanged
  TEST_ASSERT_NULL(settings_check(s));
  settings_set(s, "vbat_cut", 10.5);
  TEST_ASSERT_NOT_NULL(settings_check(s));
}

void test_save_load_round_trip() {
  MemStore store;
  Settings a = defaults();
  settings_set(a, "north", 123.5);
  settings_set(a, "trk_set", 1);
  settings_set(a, "trk_lat", 40.1234567);
  settings_set(a, "trk_lon", 29.7654321);
  settings_set(a, "trk_alt", 812.0);
  TEST_ASSERT_TRUE(settings_save(a, store));
  Settings b = defaults();
  TEST_ASSERT_FALSE(settings_equal(a, b));
  size_t n = 0;
  settings_table(&n);
  TEST_ASSERT_EQUAL(static_cast<int>(n), settings_load(b, store));
  TEST_ASSERT_TRUE(settings_equal(a, b));
  TEST_ASSERT_DOUBLE_WITHIN(1e-12, 40.1234567, b.trk_lat);

  // Saving again with nothing changed writes nothing.
  const int puts = store.puts();
  TEST_ASSERT_TRUE(settings_save(a, store));
  TEST_ASSERT_EQUAL(puts, store.puts());
}

void test_load_skips_bad_values() {
  MemStore store;
  store.put("north", 500.0);   // out of range: ignored
  store.put("latency", 100.0);
  Settings s = defaults();
  TEST_ASSERT_EQUAL(1, settings_load(s, store));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, s.north_deg);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 100.0, s.latency_ms);
  Settings empty = defaults();
  MemStore none;
  TEST_ASSERT_EQUAL(0, settings_load(empty, none));
  TEST_ASSERT_TRUE(settings_equal(empty, defaults()));
}

// ---- Battery ----

const BatteryParams kBat{10.2, 9.6, 3.0, 0.2, 2000, 1000};

BatState feed(Battery& b, double v, uint32_t& t, uint32_t ms) {
  BatState s = b.state();
  for (uint32_t i = 0; i < ms; i += 50) {
    t += 50;
    s = b.update(v, t);
  }
  return s;
}

void test_battery_states() {
  Battery b(kBat);
  uint32_t t = 0;
  TEST_ASSERT_EQUAL(static_cast<int>(BatState::kOk), static_cast<int>(feed(b, 11.8, t, 1000)));
  TEST_ASSERT_DOUBLE_WITHIN(0.01, 11.8, b.volts());
  TEST_ASSERT_EQUAL(static_cast<int>(BatState::kLow), static_cast<int>(feed(b, 10.0, t, 10000)));
  // Needs warn + hysteresis to go back to OK.
  TEST_ASSERT_EQUAL(static_cast<int>(BatState::kLow), static_cast<int>(feed(b, 10.3, t, 10000)));
  TEST_ASSERT_EQUAL(static_cast<int>(BatState::kOk), static_cast<int>(feed(b, 10.6, t, 10000)));
}

void test_battery_cutoff_needs_time_and_latches() {
  Battery b(kBat);
  uint32_t t = 0;
  feed(b, 11.0, t, 2000);
  // A 300 ms dip (motor start) is averaged away and too short anyway.
  feed(b, 8.0, t, 300);
  TEST_ASSERT_TRUE(b.state() != BatState::kCutoff);
  feed(b, 11.0, t, 5000);
  TEST_ASSERT_EQUAL(static_cast<int>(BatState::kCutoff), static_cast<int>(feed(b, 9.3, t, 8000)));
  // Recovering a little (load removed) does not clear it.
  TEST_ASSERT_EQUAL(static_cast<int>(BatState::kCutoff), static_cast<int>(feed(b, 9.9, t, 10000)));
  TEST_ASSERT_EQUAL(static_cast<int>(BatState::kOk), static_cast<int>(feed(b, 12.4, t, 10000)));
}

void test_battery_no_pack() {
  Battery b(kBat);
  uint32_t t = 0;
  TEST_ASSERT_EQUAL(static_cast<int>(BatState::kNoPack), static_cast<int>(feed(b, 0.05, t, 500)));
  TEST_ASSERT_EQUAL(static_cast<int>(BatState::kOk), static_cast<int>(feed(b, 12.0, t, 100)));
  TEST_ASSERT_DOUBLE_WITHIN(0.05, 12.0, b.volts());  // no slow ramp from 0 V
  // Pulled out while running: NOPACK at once, never a fake CUTOFF.
  TEST_ASSERT_EQUAL(static_cast<int>(BatState::kNoPack), static_cast<int>(feed(b, 0.0, t, 50)));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_table_keys_fit_nvs);
  RUN_TEST(test_set_validates);
  RUN_TEST(test_save_load_round_trip);
  RUN_TEST(test_load_skips_bad_values);
  RUN_TEST(test_battery_states);
  RUN_TEST(test_battery_cutoff_needs_time_and_latches);
  RUN_TEST(test_battery_no_pack);
  return UNITY_END();
}
