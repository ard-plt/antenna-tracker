#include <unity.h>

#include "cablewrap.h"

using namespace trk;

void setUp() {}
void tearDown() {}

constexpr double kLim = 270.0;
constexpr double kMargin = 3.0;

void test_north_offset() {
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 350.0, az_to_pan_base_deg(10.0, 20.0));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 10.0, pan_to_az_deg(-10.0, 20.0));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 30.0, pan_to_az_deg(370.0, 20.0));
}

void test_shortest_move_across_north() {
  // From pan -10 to az 10: +20 through north, not -340.
  PanMove m = choose_pan(10.0, 0.0, -10.0, kLim, kMargin);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 10.0, m.target_pan_deg);
  TEST_ASSERT_FALSE(m.unwinding);
  m = choose_pan(350.0, 0.0, 5.0, kLim, kMargin);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, -10.0, m.target_pan_deg);  // not +350
}

void test_keeps_winding_inside_limit() {
  // Aircraft circling clockwise: pan follows past 180 continuously.
  PanMove m = choose_pan(200.0, 0.0, 170.0, kLim, kMargin);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 200.0, m.target_pan_deg);
  m = choose_pan(260.0, 0.0, 250.0, kLim, kMargin);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 260.0, m.target_pan_deg);
}

void test_small_overshoot_clamps_at_limit() {
  const PanMove m = choose_pan(272.0, 0.0, 268.0, kLim, kMargin);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 270.0, m.target_pan_deg);
  TEST_ASSERT_TRUE(m.clamped);
  TEST_ASSERT_FALSE(m.unwinding);
}

void test_unwinds_the_long_way() {
  const PanMove m = choose_pan(280.0, 0.0, 268.0, kLim, kMargin);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, -80.0, m.target_pan_deg);
  TEST_ASSERT_TRUE(m.unwinding);
  const PanMove n = choose_pan(80.0, 0.0, -268.0, kLim, kMargin);  // -280 -> +80
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 80.0, n.target_pan_deg);
  TEST_ASSERT_TRUE(n.unwinding);
}

void test_result_always_inside_limits() {
  for (double cur = -kLim; cur <= kLim; cur += 7.5) {
    for (double az = 0.0; az < 360.0; az += 5.0) {
      const PanMove m = choose_pan(az, 37.0, cur, kLim, kMargin);
      TEST_ASSERT_TRUE(m.target_pan_deg >= -kLim && m.target_pan_deg <= kLim);
      if (!m.clamped) {
        TEST_ASSERT_DOUBLE_WITHIN(1e-6, az, pan_to_az_deg(m.target_pan_deg, 37.0));
      }
    }
  }
}

void test_tilt_clamp() {
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, clamp_tilt_deg(-3.0, 0.0, 90.0));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 90.0, clamp_tilt_deg(91.0, 0.0, 90.0));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 12.5, clamp_tilt_deg(12.5, 0.0, 90.0));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_north_offset);
  RUN_TEST(test_shortest_move_across_north);
  RUN_TEST(test_keeps_winding_inside_limit);
  RUN_TEST(test_small_overshoot_clamps_at_limit);
  RUN_TEST(test_unwinds_the_long_way);
  RUN_TEST(test_result_always_inside_limits);
  RUN_TEST(test_tilt_clamp);
  return UNITY_END();
}
