// TrackerCtl: modes, console commands and tracking on two simulated axes.
#include <unity.h>

#include <cmath>
#include <string>
#include <vector>

#include "sim.h"
#include "tracker_ctl.h"

using namespace trk;

constexpr double kSpd = 200.0 * 16.0 * 4.0 / 360.0;

CtlParams params() {
  CtlParams p{};
  p.pan = AxisParams{kSpd, -270.0, 270.0, 90.0, 180.0};
  p.tilt = AxisParams{kSpd, 0.0, 90.0, 45.0, 90.0};
  p.pan_home = HomingParams{0, 20.0, 180.0, 30.0, 3.0, +1, 5.0, 60.0, -7.5, 120000};
  p.tilt_home = HomingParams{-1, 0.0, 120.0, 15.0, 2.0, -1, 4.0, 40.0, 0.0, 60000};
  p.pan_unwind_margin_deg = 3.0;
  p.drift_warn_deg = 1.0;
  p.drift_fault_deg = 10.0;
  p.track_deadband_deg = 0.05;
  return p;
}

struct Capture : LineSink {
  std::vector<std::string> lines;
  void line(const char* t) override { lines.emplace_back(t); }
  bool saw(const char* needle) const {
    for (const auto& l : lines)
      if (l.find(needle) != std::string::npos) return true;
    return false;
  }
  const std::string& last() const {
    static const std::string none;
    return lines.empty() ? none : lines.back();
  }
};

struct World {
  SimAxis pan{SimStepper{}, SimHall{-7.5, 6.0, +1}, kSpd, 63.0, 0.0};
  SimAxis tilt{SimStepper{}, SimHall{0.0, 5.0, -1}, kSpd, 25.0, 0.0};
  Capture out;
  TrackerCtl ctl{pan.motor, tilt.motor, params(), out};
  uint32_t t = 1000;
  Aim aim{false, 0.0, 0.0};

  void cmd(const char* line) {
    ctl.command(parse_command(line), t, pan.hall_active(), tilt.hall_active());
  }
  void run_ms(uint32_t ms) {
    for (uint32_t i = 0; i < ms; ++i) {
      pan.motor.advance(0.001);
      tilt.motor.advance(0.001);
      ++t;
      ctl.update(t, pan.hall_active(), tilt.hall_active(), aim);
    }
  }
  void home() {
    cmd("home");
    for (int i = 0; i < 300 && ctl.mode() == Mode::kHoming; ++i) run_ms(1000);
    run_ms(5000);  // park move
  }
};

void setUp() {}
void tearDown() {}

void test_boot_state_and_not_homed_errors() {
  World w;
  TEST_ASSERT_EQUAL(static_cast<int>(Mode::kUnhomed), static_cast<int>(w.ctl.mode()));
  TEST_ASSERT_FALSE(w.ctl.drivers_enabled());
  w.cmd("goto 10 10");
  TEST_ASSERT_TRUE(w.out.last().rfind("ERR", 0) == 0);
  w.cmd("track");
  TEST_ASSERT_TRUE(w.out.last().rfind("ERR", 0) == 0);
  TEST_ASSERT_FALSE(w.ctl.drivers_enabled());
  TEST_ASSERT_FALSE(w.ctl.command(parse_command("status"), w.t, false, false));  // not ours
}

void test_home_then_park() {
  World w;
  w.cmd("home");
  TEST_ASSERT_EQUAL(static_cast<int>(Mode::kHoming), static_cast<int>(w.ctl.mode()));
  TEST_ASSERT_TRUE(w.ctl.drivers_enabled());
  w.home();
  TEST_ASSERT_EQUAL(static_cast<int>(Mode::kIdle), static_cast<int>(w.ctl.mode()));
  TEST_ASSERT_TRUE(w.ctl.homed());
  TEST_ASSERT_TRUE(w.out.saw("OK homed"));
  TEST_ASSERT_DOUBLE_WITHIN(0.05, 0.0, w.ctl.pan_deg());
  TEST_ASSERT_DOUBLE_WITHIN(0.05, 0.0, w.ctl.tilt_deg());
  TEST_ASSERT_DOUBLE_WITHIN(0.05, 0.0, w.pan.true_deg());   // really at zero
  TEST_ASSERT_DOUBLE_WITHIN(0.05, 0.0, w.tilt.true_deg());
}

void test_zero_and_goto_with_north() {
  World w;
  w.cmd("zero");
  TEST_ASSERT_EQUAL(static_cast<int>(Mode::kIdle), static_cast<int>(w.ctl.mode()));
  TEST_ASSERT_TRUE(w.ctl.drivers_enabled());
  TEST_ASSERT_DOUBLE_WITHIN(1e-6, 0.0, w.ctl.pan_deg());
  w.cmd("north 90");
  w.cmd("goto 100 20");
  w.run_ms(3000);
  TEST_ASSERT_DOUBLE_WITHIN(0.05, 10.0, w.ctl.pan_deg());
  TEST_ASSERT_DOUBLE_WITHIN(0.05, 20.0, w.ctl.tilt_deg());
  TEST_ASSERT_DOUBLE_WITHIN(0.05, 100.0, w.ctl.head_az_deg());
  w.cmd("goto 80 -10");  // below the tilt range: clamped to 0
  w.run_ms(3000);
  TEST_ASSERT_DOUBLE_WITHIN(0.05, -10.0, w.ctl.pan_deg());
  TEST_ASSERT_DOUBLE_WITHIN(0.05, 0.0, w.ctl.tilt_deg());
}

void test_track_hold_and_unwind() {
  World w;
  w.cmd("zero");
  w.cmd("track");
  TEST_ASSERT_EQUAL(static_cast<int>(Mode::kTracking), static_cast<int>(w.ctl.mode()));
  w.aim = Aim{true, 350.0, 30.0};
  w.run_ms(3000);
  TEST_ASSERT_DOUBLE_WITHIN(0.05, -10.0, w.ctl.pan_deg());  // short way through north
  TEST_ASSERT_DOUBLE_WITHIN(0.05, 30.0, w.ctl.tilt_deg());

  w.aim.valid = false;  // NEAR / HOLD from the telemetry side
  w.run_ms(100);
  TEST_ASSERT_EQUAL(static_cast<int>(Mode::kHold), static_cast<int>(w.ctl.mode()));
  w.run_ms(2000);
  TEST_ASSERT_DOUBLE_WITHIN(0.05, -10.0, w.ctl.pan_deg());

  // Aircraft circling clockwise: pan winds up to the limit, then unwinds.
  w.aim.valid = true;
  for (double az = 0.0; az <= 265.0; az += 5.0) {
    w.aim.az_deg = az;
    w.run_ms(200);
  }
  w.run_ms(1000);
  TEST_ASSERT_EQUAL(static_cast<int>(Mode::kTracking), static_cast<int>(w.ctl.mode()));
  TEST_ASSERT_DOUBLE_WITHIN(0.05, 265.0, w.ctl.pan_deg());
  w.aim.az_deg = 280.0;
  w.run_ms(6000);
  TEST_ASSERT_DOUBLE_WITHIN(0.05, -80.0, w.ctl.pan_deg());
  TEST_ASSERT_TRUE(w.out.saw("unwind"));

  w.cmd("stop");
  TEST_ASSERT_EQUAL(static_cast<int>(Mode::kIdle), static_cast<int>(w.ctl.mode()));
  TEST_ASSERT_TRUE(w.ctl.drivers_enabled());  // holding torque stays on
}

void test_homing_failure_is_fault() {
  World w;
  w.pan.hall.width_deg = 0.0;  // sensor unplugged
  w.home();
  TEST_ASSERT_EQUAL(static_cast<int>(Mode::kFault), static_cast<int>(w.ctl.mode()));
  TEST_ASSERT_FALSE(w.ctl.drivers_enabled());
  TEST_ASSERT_TRUE(w.out.saw("FAULT pan homing: hall not found"));
  w.cmd("goto 10 10");
  TEST_ASSERT_TRUE(w.out.last().rfind("ERR", 0) == 0);
  w.cmd("zero");  // manual fallback still works
  TEST_ASSERT_EQUAL(static_cast<int>(Mode::kIdle), static_cast<int>(w.ctl.mode()));
}

void test_drift_corrected_while_tracking_and_fault_when_huge() {
  World w;
  w.home();
  w.cmd("track");
  w.aim = Aim{true, 300.0, 10.0};  // pan -60
  w.run_ms(3000);
  w.pan.slip_deg = 2.0;            // lost steps
  w.aim.az_deg = 30.0;             // swing up through the hall edge
  w.run_ms(3000);
  TEST_ASSERT_TRUE(w.out.saw("DRIFT pan err=-2.0 corrected") || w.out.saw("DRIFT pan err=-1.9 corrected"));
  TEST_ASSERT_DOUBLE_WITHIN(0.06, w.pan.true_deg(), w.ctl.pan_deg());
  TEST_ASSERT_DOUBLE_WITHIN(0.05, 30.0, w.ctl.pan_deg());

  w.aim.az_deg = 300.0;
  w.run_ms(3000);
  w.pan.slip_deg += 15.0;
  w.aim.az_deg = 60.0;
  w.run_ms(4000);
  TEST_ASSERT_EQUAL(static_cast<int>(Mode::kFault), static_cast<int>(w.ctl.mode()));
  TEST_ASSERT_FALSE(w.ctl.drivers_enabled());
  TEST_ASSERT_TRUE(w.out.saw("FAULT pan drift"));
}

void test_stop_during_homing() {
  World w;
  w.cmd("home");
  w.run_ms(500);
  w.cmd("stop");
  TEST_ASSERT_EQUAL(static_cast<int>(Mode::kUnhomed), static_cast<int>(w.ctl.mode()));
  TEST_ASSERT_FALSE(w.ctl.drivers_enabled());
  w.run_ms(2000);
  w.cmd("home");  // can start again
  TEST_ASSERT_EQUAL(static_cast<int>(Mode::kHoming), static_cast<int>(w.ctl.mode()));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_boot_state_and_not_homed_errors);
  RUN_TEST(test_home_then_park);
  RUN_TEST(test_zero_and_goto_with_north);
  RUN_TEST(test_track_hold_and_unwind);
  RUN_TEST(test_homing_failure_is_fault);
  RUN_TEST(test_drift_corrected_while_tracking_and_fault_when_huge);
  RUN_TEST(test_stop_during_homing);
  return UNITY_END();
}
