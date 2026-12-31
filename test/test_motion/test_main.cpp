// SimStepper, Axis, Homing and DriftCheck against a simulated axis whose true
// starting angle the firmware does not know.
#include <unity.h>

#include <cmath>

#include "axis.h"
#include "homing.h"
#include "sim.h"

using namespace trk;

void setUp() {}
void tearDown() {}

constexpr double kSpd = 200.0 * 16.0 * 5.0 / 360.0;  // 44.44 steps/deg, as config.h
const AxisParams kPan{kSpd, -270.0, 270.0, 90.0, 180.0, false};
const AxisParams kTilt{kSpd, 0.0, 90.0, 45.0, 90.0, false};
constexpr double kPanHall = -7.5;  // PAN_HALL_OFFSET_DEG = 7.5

HomingParams pan_homing() {
  return HomingParams{0, 20.0, 180.0, 30.0, 3.0, +1, 5.0, 60.0, kPanHall, 120000};
}
HomingParams tilt_homing() {
  return HomingParams{-1, 0.0, 120.0, 15.0, 2.0, -1, 4.0, 40.0, 0.0, 60000};
}

struct Rig {
  SimAxis sim;
  Axis axis;
  Rig(double start_true_deg, const SimHall& hall, const AxisParams& ap)
      : sim{SimStepper{}, hall, ap.steps_per_deg, start_true_deg, 0.0}, axis(sim.motor, ap) {}
  void tick() { sim.motor.advance(0.001); }
  void settle() {
    for (int i = 0; i < 60000 && axis.running(); ++i) tick();
  }
};

SimHall pan_hall() { return SimHall{kPanHall, 6.0, +1}; }
SimHall tilt_hall() { return SimHall{0.0, 5.0, -1}; }

struct HomingRun {
  HomingStatus status;
  double max_excursion_deg;
  uint32_t t_ms;
};

HomingRun run_homing(Rig& r, Homing& h) {
  uint32_t t = 1000;
  const double start = r.sim.true_deg();
  double excursion = 0.0;
  h.start(r.axis, r.sim.hall_active(), t);
  HomingStatus s = HomingStatus::kRunning;
  while (s == HomingStatus::kRunning && t < 400000) {
    r.tick();
    ++t;
    excursion = std::fmax(excursion, std::fabs(r.sim.true_deg() - start));
    s = h.update(r.axis, r.sim.hall_active(), t);
  }
  return HomingRun{s, excursion, t};
}

// ---- SimStepper ----

void test_sim_trapezoid_timing() {
  SimStepper m;
  m.set_speed_hz(3200);  // 1 s to cover the distance
  m.set_accel(6400);     // 180 deg/s^2
  m.move_to(3200);       // 90 deg: 0.5 s ramp + 0.5 s ramp + 0.5 s cruise = 1.5 s
  double vmax = 0.0;
  for (int i = 0; i < 1450; ++i) {
    m.advance(0.001);
    vmax = std::fmax(vmax, std::fabs(m.velocity()));
  }
  TEST_ASSERT_TRUE(m.running());
  for (int i = 0; i < 150; ++i) m.advance(0.001);
  TEST_ASSERT_FALSE(m.running());
  TEST_ASSERT_EQUAL_INT32(3200, m.position());
  TEST_ASSERT_TRUE(vmax <= 3200.0 + 1e-6);
}

void test_sim_reverses_and_stops() {
  SimStepper m;
  m.set_speed_hz(3000);
  m.set_accel(6000);
  m.move_to(5000);
  for (int i = 0; i < 300; ++i) m.advance(0.001);
  m.move_to(-1000);
  for (int i = 0; i < 5000; ++i) m.advance(0.001);
  TEST_ASSERT_EQUAL_INT32(-1000, m.position());

  m.move_to(100000);
  for (int i = 0; i < 1000; ++i) m.advance(0.001);  // at full speed
  const double v = m.velocity();
  const double expect = m.exact_position() + v * v / (2.0 * 6000.0);
  m.stop();
  for (int i = 0; i < 3000; ++i) m.advance(0.001);
  TEST_ASSERT_FALSE(m.running());
  TEST_ASSERT_DOUBLE_WITHIN(5.0, expect, m.exact_position());
}

// ---- Axis ----

void test_axis_goto_clamps_to_limits() {
  Rig r(0.0, pan_hall(), kPan);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 270.0, r.axis.goto_deg(300.0));
  r.settle();
  TEST_ASSERT_DOUBLE_WITHIN(0.03, 270.0, r.axis.position_deg());
  Rig t(0.0, tilt_hall(), kTilt);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, t.axis.goto_deg(-5.0));
}

void test_axis_set_position_keeps_goto_target() {
  Rig r(0.0, pan_hall(), kPan);
  r.axis.goto_deg(90.0);
  for (int i = 0; i < 500; ++i) r.tick();
  r.axis.set_position_deg(r.axis.position_deg() + 2.0);  // "we were 2 deg further than we thought"
  r.settle();
  TEST_ASSERT_DOUBLE_WITHIN(0.03, 90.0, r.axis.position_deg());
  TEST_ASSERT_DOUBLE_WITHIN(0.03, 88.0, r.sim.true_deg());
}

// ---- SimHall ----

void test_sim_hall_band() {
  const SimHall up{0.0, 6.0, +1};
  TEST_ASSERT_TRUE(up.active(0.0));
  TEST_ASSERT_TRUE(up.active(5.9));
  TEST_ASSERT_FALSE(up.active(-0.1));
  TEST_ASSERT_FALSE(up.active(6.1));
  TEST_ASSERT_TRUE(up.active(361.0));   // same magnet one turn later
  TEST_ASSERT_TRUE(up.active(-358.0));
  const SimHall down{0.0, 5.0, -1};
  TEST_ASSERT_TRUE(down.active(-3.0));
  TEST_ASSERT_TRUE(down.active(0.0));
  TEST_ASSERT_FALSE(down.active(1.0));
}

// ---- Homing ----

void test_pan_homing_from_many_starts() {
  // Within +/-170 deg of zero: further out, the hall one turn away can be
  // nearer than the right one (docs/DESIGN.md: turn the head near the mark first).
  const double starts[] = {-170.0, -60.0, -9.0, -7.0, -3.0, 2.0, 40.0, 120.0, 170.0};
  for (double s : starts) {
    Rig r(s, pan_hall(), kPan);
    Homing h(pan_homing());
    const HomingRun run = run_homing(r, h);
    TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(HomingStatus::kDone), static_cast<int>(run.status),
                              h.error());
    // After homing the firmware's angle equals the true angle.
    TEST_ASSERT_DOUBLE_WITHIN(0.05, r.sim.true_deg(), r.axis.position_deg());
    TEST_ASSERT_TRUE(run.max_excursion_deg <= 180.0 + 6.0);
  }
}

void test_pan_homing_fails_without_hall() {
  Rig r(30.0, SimHall{0.0, 0.0, +1}, kPan);  // zero width: never active
  Homing h(pan_homing());
  const HomingRun run = run_homing(r, h);
  TEST_ASSERT_EQUAL(static_cast<int>(HomingStatus::kFailed), static_cast<int>(run.status));
  TEST_ASSERT_EQUAL_STRING("hall not found", h.error());
  TEST_ASSERT_TRUE(run.max_excursion_deg <= 180.0 + 6.0);
  TEST_ASSERT_FALSE(r.axis.running());
}

void test_homing_timeout() {
  HomingParams p = pan_homing();
  p.timeout_ms = 2000;
  Rig r(150.0, pan_hall(), kPan);
  Homing h(p);
  const HomingRun run = run_homing(r, h);
  TEST_ASSERT_EQUAL(static_cast<int>(HomingStatus::kFailed), static_cast<int>(run.status));
  TEST_ASSERT_EQUAL_STRING("homing timeout", h.error());
}

void test_tilt_homing_one_sided() {
  const double starts[] = {37.0, 89.0, -2.0, 1.0};
  for (double s : starts) {
    Rig r(s, tilt_hall(), kTilt);
    Homing h(tilt_homing());
    const HomingRun run = run_homing(r, h);
    TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(HomingStatus::kDone), static_cast<int>(run.status),
                              h.error());
    TEST_ASSERT_DOUBLE_WITHIN(0.05, r.sim.true_deg(), r.axis.position_deg());
  }
}

// ---- Drift check ----

const DriftParams kDrift{+1, kPanHall, 1.0, 10.0};

// Home perfectly, add slip, then sweep from -40 to +40 through the hall edge.
DriftEvent sweep_with_slip(Rig& r, double slip_deg, double from, double to) {
  r.axis.set_position_deg(r.sim.true_deg());
  r.axis.goto_deg(from);
  r.settle();
  r.sim.slip_deg = slip_deg;
  DriftCheck d(kDrift);
  d.reset(r.axis, r.sim.hall_active());
  r.axis.goto_deg(to);
  DriftEvent seen{DriftEvent::Kind::kNone, 0.0};
  for (int i = 0; i < 60000 && r.axis.running(); ++i) {
    r.tick();
    const DriftEvent e = d.update(r.axis, r.sim.hall_active());
    if (e.kind != DriftEvent::Kind::kNone) seen = e;
  }
  return seen;
}

void test_drift_small_is_ok() {
  Rig r(0.0, pan_hall(), kPan);
  const DriftEvent e = sweep_with_slip(r, 0.3, -40.0, 40.0);
  TEST_ASSERT_EQUAL(static_cast<int>(DriftEvent::Kind::kOk), static_cast<int>(e.kind));
  TEST_ASSERT_DOUBLE_WITHIN(0.06, -0.3, e.err_deg);
  TEST_ASSERT_DOUBLE_WITHIN(0.06, r.sim.true_deg() - 0.3, r.axis.position_deg());  // not corrected
}

void test_drift_large_is_corrected() {
  Rig r(0.0, pan_hall(), kPan);
  const DriftEvent e = sweep_with_slip(r, 2.0, -40.0, 40.0);
  TEST_ASSERT_EQUAL(static_cast<int>(DriftEvent::Kind::kCorrected), static_cast<int>(e.kind));
  TEST_ASSERT_DOUBLE_WITHIN(0.06, -2.0, e.err_deg);
  TEST_ASSERT_DOUBLE_WITHIN(0.06, r.sim.true_deg(), r.axis.position_deg());
  TEST_ASSERT_DOUBLE_WITHIN(0.05, 40.0, r.axis.position_deg());  // goto still lands on target
}

void test_drift_huge_is_fault() {
  Rig r(0.0, pan_hall(), kPan);
  const DriftEvent e = sweep_with_slip(r, -15.0, -60.0, 60.0);
  TEST_ASSERT_EQUAL(static_cast<int>(DriftEvent::Kind::kFault), static_cast<int>(e.kind));
}

void test_drift_ignores_downward_crossing() {
  // The reference edge is the one met moving up; the other side of the band
  // differs by the magnet width, so downward crossings are not checked.
  Rig r(0.0, pan_hall(), kPan);
  const DriftEvent e = sweep_with_slip(r, 2.0, 40.0, -40.0);
  TEST_ASSERT_EQUAL(static_cast<int>(DriftEvent::Kind::kNone), static_cast<int>(e.kind));
}

void test_reversed_axis_same_angles_opposite_motor() {
  SimStepper fwd, rev;
  AxisParams p = kPan;
  Axis a(fwd, p);
  p.reversed = true;
  Axis b(rev, p);
  auto settle = [&] { for (int i = 0; i < 20000 && (a.running() || b.running()); ++i) { fwd.advance(0.001); rev.advance(0.001); } };
  a.goto_deg(90.0);
  b.goto_deg(90.0);
  settle();
  TEST_ASSERT_EQUAL_INT32(4000, fwd.position());  // 90 deg at 5:1 = 1.25 motor turns
  TEST_ASSERT_EQUAL_INT32(-4000, rev.position());
  TEST_ASSERT_DOUBLE_WITHIN(0.02, 90.0, b.position_deg());
  b.set_position_deg(10.0);  // zeroing works on the reversed counter too
  b.move_by_deg(5.0, 30.0);
  settle();
  TEST_ASSERT_DOUBLE_WITHIN(0.03, 15.0, b.position_deg());
  TEST_ASSERT_TRUE(rev.position() < -4000);
  b.goto_deg(-400.0);  // soft limits stay in axis degrees
  settle();
  TEST_ASSERT_DOUBLE_WITHIN(0.02, -270.0, b.position_deg());

  p.reversed = false;  // switching keeps the angle and does not move the motor
  const int32_t raw = rev.position();
  b.set_params(p);
  settle();
  TEST_ASSERT_DOUBLE_WITHIN(0.02, -270.0, b.position_deg());
  TEST_ASSERT_EQUAL_INT32(raw, rev.position());
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_sim_trapezoid_timing);
  RUN_TEST(test_sim_reverses_and_stops);
  RUN_TEST(test_axis_goto_clamps_to_limits);
  RUN_TEST(test_axis_set_position_keeps_goto_target);
  RUN_TEST(test_sim_hall_band);
  RUN_TEST(test_pan_homing_from_many_starts);
  RUN_TEST(test_pan_homing_fails_without_hall);
  RUN_TEST(test_homing_timeout);
  RUN_TEST(test_tilt_homing_one_sided);
  RUN_TEST(test_drift_small_is_ok);
  RUN_TEST(test_drift_large_is_corrected);
  RUN_TEST(test_drift_huge_is_fault);
  RUN_TEST(test_drift_ignores_downward_crossing);
  RUN_TEST(test_reversed_axis_same_angles_opposite_motor);
  return UNITY_END();
}
