// TrackerApp: settings survive a reboot, battery faults, simulator-only keys.
#include <unity.h>

#include <string>
#include <vector>

#include "ctl_params.h"
#include "sim.h"
#include "tracker_app.h"

using namespace trk;

void setUp() {}
void tearDown() {}

struct Capture : LineSink {
  std::vector<std::string> lines;
  void line(const char* t) override { lines.emplace_back(t); }
  bool saw(const char* needle) const {
    for (const auto& l : lines)
      if (l.find(needle) != std::string::npos) return true;
    return false;
  }
};

struct Rig {
  SimStepper pan, tilt;
  Capture out;
  TrackerApp app;
  uint32_t t = 1000;
  Rig(KvStore& store, bool simulated)
      : app(pan, tilt, store, out, make_app_config(simulated, 500), default_settings()) {
    app.begin(t);
  }
  void cmd(const char* s) { app.on_line(s, t); }
  void run_ms(uint32_t ms, double vbat) {
    for (uint32_t i = 0; i < ms; ++i) {
      pan.advance(0.001);
      tilt.advance(0.001);
      ++t;
      app.update(t, false, false, vbat);
    }
  }
};

void test_settings_survive_reboot() {
  MemStore flash;
  {
    Rig r(flash, false);
    r.cmd("north 42.5");
    r.cmd("trackerpos 40.1 29.9 120");
    r.cmd("set latency 400");
    TEST_ASSERT_TRUE(r.app.unsaved());
    r.cmd("save");
    TEST_ASSERT_TRUE(r.out.saw("OK saved"));
    TEST_ASSERT_FALSE(r.app.unsaved());
    r.cmd("set pan_speed 30");  // not saved
  }
  Rig r(flash, false);  // power cycle
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 42.5, r.app.ctl().north_deg());
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 400.0, r.app.settings().latency_ms);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 90.0, r.app.settings().pan_speed);
  GeoPoint g{};
  OriginSource src;
  TEST_ASSERT_TRUE(r.app.tracker().origin(&g, &src));
  TEST_ASSERT_EQUAL(static_cast<int>(OriginSource::kManual), static_cast<int>(src));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 40.1, g.lat_deg);

  r.cmd("trackerpos clear");
  r.cmd("defaults");
  TEST_ASSERT_FALSE(r.app.tracker().origin(&g, &src));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, r.app.ctl().north_deg());
  TEST_ASSERT_TRUE(r.app.unsaved());
}

void test_battery_cutoff_faults_and_blocks() {
  MemStore flash;
  Rig r(flash, false);
  r.run_ms(500, 11.9);
  r.cmd("zero");
  TEST_ASSERT_TRUE(r.app.ctl().drivers_enabled());
  r.run_ms(10000, 9.3);
  TEST_ASSERT_EQUAL(static_cast<int>(Mode::kFault), static_cast<int>(r.app.ctl().mode()));
  TEST_ASSERT_FALSE(r.app.ctl().drivers_enabled());
  TEST_ASSERT_TRUE(r.out.saw("WARN battery low"));
  TEST_ASSERT_TRUE(r.out.saw("FAULT battery cutoff"));
  r.cmd("zero");
  TEST_ASSERT_FALSE(r.app.ctl().drivers_enabled());
  r.run_ms(10000, 12.4);  // swapped pack
  r.cmd("zero");
  TEST_ASSERT_TRUE(r.app.ctl().drivers_enabled());
}

void test_pack_pulled_while_enabled_is_fault() {
  MemStore flash;
  Rig r(flash, false);
  r.run_ms(500, 11.9);
  r.cmd("zero");
  r.run_ms(200, 0.0);
  TEST_ASSERT_TRUE(r.out.saw("FAULT battery disconnected"));
}

void test_usb_only_board_still_works() {
  MemStore flash;
  Rig r(flash, false);
  r.run_ms(500, 0.02);  // no pack: ADC reads ~0
  TEST_ASSERT_TRUE(r.out.saw("no battery pack"));
  r.cmd("zero");
  TEST_ASSERT_TRUE(r.app.ctl().drivers_enabled());
}

void test_sim_keys_only_in_sim_builds() {
  MemStore flash;
  Rig real(flash, false);
  real.cmd("set slip_pan 3");
  TEST_ASSERT_TRUE(real.out.saw("ERR set: unknown key slip_pan"));
  MemStore flash2;
  Rig sim(flash2, true);
  sim.cmd("set slip_pan 3");
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 3.0, sim.app.sim_slip_pan_deg);
}

void test_save_refuses_bad_combination_and_set_during_homing() {
  MemStore flash;
  Rig r(flash, false);
  r.cmd("set drift_warn 15");
  TEST_ASSERT_TRUE(r.out.saw("ERR set: drift_warn must be below drift_fault"));
  r.cmd("home");
  r.cmd("set pan_speed 50");
  TEST_ASSERT_TRUE(r.out.saw("ERR busy homing"));
}

void test_driver_flt_pin() {
  MemStore flash;
  Rig r(flash, false);
  r.run_ms(200, 11.9);
  r.cmd("zero");
  r.app.set_driver_flt(true, false);  // not wired: ignored, and never called ok
  r.run_ms(1500, 11.9);
  TEST_ASSERT_TRUE(r.app.ctl().drivers_enabled());
  TEST_ASSERT_TRUE(r.out.saw("flt=na"));
  TEST_ASSERT_FALSE(r.out.saw("flt=ok"));

  r.app.set_driver_flt(false, false);
  r.cmd("set flt_wired 1");
  r.run_ms(1500, 11.9);
  TEST_ASSERT_TRUE(r.out.saw("flt=ok"));
  r.app.set_driver_flt(false, true);  // short spike: nothing
  r.run_ms(20, 11.9);
  r.app.set_driver_flt(false, false);
  r.run_ms(200, 11.9);
  TEST_ASSERT_TRUE(r.app.ctl().drivers_enabled());

  r.app.set_driver_flt(false, true);  // real fault
  r.run_ms(1500, 11.9);
  TEST_ASSERT_FALSE(r.app.ctl().drivers_enabled());
  TEST_ASSERT_TRUE(r.out.saw("FAULT tilt driver FLT"));
  TEST_ASSERT_TRUE(r.out.saw("flt=tilt"));
  r.cmd("status");
  TEST_ASSERT_TRUE(r.out.saw("STATUS drivers outputs=off pan=ok tilt=FAULT"));
  r.cmd("zero");                      // still faulty: off again
  r.run_ms(100, 11.9);
  TEST_ASSERT_FALSE(r.app.ctl().drivers_enabled());
  r.app.set_driver_flt(false, false);
  r.run_ms(100, 11.9);
  TEST_ASSERT_TRUE(r.out.saw("tilt driver FLT cleared"));
  r.cmd("zero");
  r.run_ms(200, 11.9);
  TEST_ASSERT_TRUE(r.app.ctl().drivers_enabled());
}

void test_longest_st_line_is_whole() {
  MemStore flash;
  Rig r(flash, true);
  r.cmd("set flt_wired 1");
  r.app.set_crc_errors(4000000000u);
  r.t = 4000000000u;
  r.app.sim_vbat_v = 9.0;
  r.run_ms(12000, 9.0);
  TEST_ASSERT_TRUE(r.out.saw("CUTOFF unsaved SIM"));
}

void test_motor_direction_setting() {
  MemStore flash;
  {
    Rig r(flash, false);
    r.cmd("zero");
    r.cmd("goto 90 45");
    r.run_ms(4000, 11.9);
    TEST_ASSERT_EQUAL_INT32(4000, r.pan.position());   // 5:1 gears, 16 microsteps
    TEST_ASSERT_EQUAL_INT32(2000, r.tilt.position());
    r.cmd("set tilt_rev 1");  // away from the mark: refused, nothing changes
    TEST_ASSERT_TRUE(r.out.saw("ERR set: go back to the start position first"));
    r.cmd("goto 0 0");
    r.cmd("set tilt_rev 1");  // still moving
    TEST_ASSERT_TRUE(r.out.saw("ERR set: stop first"));
    r.run_ms(4000, 11.9);
    TEST_ASSERT_FALSE(r.app.unsaved());
    r.cmd("set tilt_rev 1");
    TEST_ASSERT_TRUE(r.out.saw("OK tilt_rev=1"));
    r.cmd("goto 90 45");
    r.run_ms(4000, 11.9);
    TEST_ASSERT_EQUAL_INT32(4000, r.pan.position());    // pan unchanged
    TEST_ASSERT_EQUAL_INT32(-2000, r.tilt.position());  // tilt motor the other way
    TEST_ASSERT_DOUBLE_WITHIN(0.03, 45.0, r.app.ctl().tilt_deg());
    r.cmd("defaults");  // would flip it back while tilted
    TEST_ASSERT_TRUE(r.out.saw("ERR defaults: go back"));
    r.cmd("save");
  }
  Rig r(flash, false);  // power cycle: the direction is kept
  r.cmd("set pan_rev 1");  // no start position yet: allowed
  TEST_ASSERT_TRUE(r.out.saw("OK pan_rev=1"));
  r.cmd("zero");
  r.cmd("goto 10 10");
  r.run_ms(3000, 11.9);
  TEST_ASSERT_TRUE(r.pan.position() < -400);
  TEST_ASSERT_TRUE(r.tilt.position() < -400);
  TEST_ASSERT_DOUBLE_WITHIN(0.03, 10.0, r.app.ctl().pan_deg());
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_settings_survive_reboot);
  RUN_TEST(test_battery_cutoff_faults_and_blocks);
  RUN_TEST(test_pack_pulled_while_enabled_is_fault);
  RUN_TEST(test_usb_only_board_still_works);
  RUN_TEST(test_sim_keys_only_in_sim_builds);
  RUN_TEST(test_save_refuses_bad_combination_and_set_during_homing);
  RUN_TEST(test_driver_flt_pin);
  RUN_TEST(test_longest_st_line_is_whole);
  RUN_TEST(test_motor_direction_setting);
  return UNITY_END();
}
