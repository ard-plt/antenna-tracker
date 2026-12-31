// TrackerCtl: modes, console commands and tracking on two simulated axes.
#include <unity.h>

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "sim.h"
#include "tracker_ctl.h"

using namespace trk;

constexpr double kSpd = 200.0 * 16.0 * 5.0 / 360.0;

CtlParams params() {
  CtlParams p{};
  p.pan = AxisParams{kSpd, -270.0, 270.0, 90.0, 180.0, false};
  p.tilt = AxisParams{kSpd, 0.0, 90.0, 45.0, 90.0, false};
  p.pan_home = HomingParams{0, 20.0, 180.0, 30.0, 3.0, +1, 5.0, 60.0, -7.5, 120000};
  p.tilt_home = HomingParams{-1, 0.0, 120.0, 15.0, 2.0, -1, 4.0, 40.0, 0.0, 60000};
  p.pan_unwind_margin_deg = 3.0;
  p.drift_warn_deg = 1.0;
  p.drift_fault_deg = 10.0;
  p.track_deadband_deg = 0.05;
  p.overhead_el_deg = 90.0;  // off, except in the overhead test
  p.overhead_min_speed_mps = 3.0;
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


double angle_between_deg(double az1, double el1, double az2, double el2) {
  const double d = 3.14159265358979323846 / 180.0;
  const double x1 = std::cos(el1 * d) * std::sin(az1 * d), y1 = std::cos(el1 * d) * std::cos(az1 * d),
               z1 = std::sin(el1 * d);
  const double x2 = std::cos(el2 * d) * std::sin(az2 * d), y2 = std::cos(el2 * d) * std::cos(az2 * d),
               z2 = std::sin(el2 * d);
  double c = x1 * x2 + y1 * y2 + z1 * z2;
  if (c > 1.0) c = 1.0;
  if (c < -1.0) c = -1.0;
  return std::acos(c) / d;
}

// Fly east at 22 m/s, 80 m up, passing 5 m north of the tracker. Returns the
// worst pointing error (head vs aircraft) once the head has caught up.
double fly_overhead(double overhead_el_deg, double offset_m, World& w) {
  CtlParams p = w.ctl.params();
  p.overhead_el_deg = overhead_el_deg;
  w.ctl.set_params(p);
  w.pan.start_true_deg = 0.0;  // `zero` really at the mark, so the drift check agrees
  w.tilt.start_true_deg = 0.0;
  w.cmd("zero");
  w.cmd("track");
  double worst = 0.0;
  for (double tt = 0.0; tt < 60.0; tt += 0.02) {
    const double e = -660.0 + 22.0 * tt, n = offset_m, u = 80.0;
    const double az = std::fmod(std::atan2(e, n) * 180.0 / 3.14159265358979323846 + 360.0, 360.0);
    const double el = std::atan2(u, std::hypot(e, n)) * 180.0 / 3.14159265358979323846;
    w.aim = Aim{true, az, el, 0.0, 22.0, std::hypot(e, n)};
    w.run_ms(20);
    if (tt > 10.0) {
      worst = std::fmax(worst, angle_between_deg(w.ctl.head_az_deg(), w.ctl.tilt_deg(), az, el));
    }
  }
  return worst;
}

void test_overhead_pass_strategy() {
  // 2 m off: pan cannot follow the azimuth, so it turns early.
  World plain, smart;
  const double worst_plain = fly_overhead(90.0, 2.0, plain);  // strategy off
  const double worst_smart = fly_overhead(75.0, 2.0, smart);
  std::printf("2 m pass worst error: plain %.1f deg, strategy %.1f deg\n", worst_plain, worst_smart);
  TEST_ASSERT_TRUE(smart.out.saw("pan turns to the exit side early"));
  TEST_ASSERT_TRUE(worst_smart < 0.7 * worst_plain);
  TEST_ASSERT_DOUBLE_WITHIN(1.0, 90.0, smart.ctl.head_az_deg());

  // 15 m off (still above 75 deg): pan keeps up, so no early turn, no worse than plain.
  World plain2, smart2;
  const double wp = fly_overhead(90.0, 15.0, plain2);
  const double ws = fly_overhead(75.0, 15.0, smart2);
  std::printf("15 m pass worst error: plain %.1f deg, strategy %.1f deg\n", wp, ws);
  TEST_ASSERT_TRUE(smart2.out.saw("INFO overhead pass"));
  TEST_ASSERT_FALSE(smart2.out.saw("early"));
  TEST_ASSERT_TRUE(ws <= wp + 0.2);
}

void test_near_and_low_el_never_leave_tilt_range() {
  World w;
  w.cmd("zero");
  w.cmd("track");
  w.aim = Aim{true, 10.0, -90.0, 0.0, 0.0, 100.0};  // parked-GPS fix below the antenna
  w.run_ms(3000);
  TEST_ASSERT_DOUBLE_WITHIN(0.05, 0.0, w.ctl.tilt_deg());
  w.aim = Aim{true, 10.0, 95.0, 0.0, 0.0, 0.0};
  w.run_ms(3000);
  TEST_ASSERT_DOUBLE_WITHIN(0.05, 90.0, w.ctl.tilt_deg());
  const double pan = w.ctl.pan_deg();
  w.aim = Aim{false, 200.0, 45.0, 0.0, 0.0, 10.0};  // NEAR: hold
  w.run_ms(3000);
  TEST_ASSERT_DOUBLE_WITHIN(1e-6, pan, w.ctl.pan_deg());
  TEST_ASSERT_DOUBLE_WITHIN(0.05, 90.0, w.ctl.tilt_deg());
}

void test_inhibit_blocks_home_and_zero() {
  World w;
  w.ctl.set_inhibit("battery low");
  w.cmd("home");
  TEST_ASSERT_EQUAL_STRING("ERR battery low", w.out.last().c_str());
  w.cmd("zero");
  TEST_ASSERT_EQUAL_STRING("ERR battery low", w.out.last().c_str());
  TEST_ASSERT_FALSE(w.ctl.drivers_enabled());
  w.ctl.set_inhibit(nullptr);
  w.cmd("zero");
  TEST_ASSERT_TRUE(w.ctl.drivers_enabled());
}

void test_set_params_changes_speed() {
  World w;
  w.cmd("zero");
  CtlParams p = w.ctl.params();
  p.pan.max_speed_deg_s = 10.0;
  w.ctl.set_params(p);
  w.cmd("goto 90 0");
  w.run_ms(3000);  // at 10 deg/s: about 30 deg after 3 s
  TEST_ASSERT_TRUE(w.ctl.pan_deg() > 20.0 && w.ctl.pan_deg() < 35.0);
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
  RUN_TEST(test_overhead_pass_strategy);
  RUN_TEST(test_near_and_low_el_never_leave_tilt_range);
  RUN_TEST(test_inhibit_blocks_home_and_zero);
  RUN_TEST(test_set_params_changes_speed);
  return UNITY_END();
}
