#include <unity.h>

#include <cmath>

#include "angles.h"
#include "pointing.h"

using namespace trk;

void setUp() {}
void tearDown() {}

static Pointing pt(double e, double n, double u, double prev_az = 0.0, double prev_el = 0.0) {
  return enu_to_pointing(Enu{e, n, u}, 15.0, prev_az, prev_el);
}

void test_cardinal_directions() {
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, pt(0, 1000, 0).az_deg);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 90.0, pt(1000, 0, 0).az_deg);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 180.0, pt(0, -1000, 0).az_deg);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 270.0, pt(-1000, 0, 0).az_deg);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 45.0, pt(1000, 1000, 0).az_deg);
}

void test_azimuth_across_north() {
  // Just west of north must be ~359.9, never negative, never 360.
  const double az_w = pt(-1, 1000, 0).az_deg;
  const double az_e = pt(1, 1000, 0).az_deg;
  TEST_ASSERT_TRUE(az_w > 359.9 && az_w < 360.0);
  TEST_ASSERT_TRUE(az_e > 0.0 && az_e < 0.1);
  TEST_ASSERT_TRUE(pt(-1e-12, 1000, 0).az_deg < 360.0);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, az_for_print(359.97, 0.1));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 359.9, az_for_print(359.9, 0.1));
}

void test_elevation_and_distance() {
  const Pointing p = pt(0, 1000, 1000);
  TEST_ASSERT_TRUE(p.valid);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 45.0, p.el_deg);
  TEST_ASSERT_DOUBLE_WITHIN(1e-6, std::sqrt(2.0) * 1000.0, p.slant_m);
  TEST_ASSERT_DOUBLE_WITHIN(1e-6, 1000.0, p.horiz_m);
  TEST_ASSERT_TRUE(pt(500, 0, -10).el_deg < 0.0);  // below the horizon
}

void test_overhead_keeps_previous_azimuth() {
  const Pointing p = pt(0.0, 0.0, 120.0, 123.0, 80.0);
  TEST_ASSERT_TRUE(p.valid);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 90.0, p.el_deg);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 123.0, p.az_deg);
  // Nearly overhead (0.2 m off): azimuth noise is ignored too.
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 123.0, pt(0.2, -0.1, 120.0, 123.0).az_deg);
}

void test_too_close_is_invalid_and_holds() {
  const Pointing p = pt(3.0, 4.0, 0.0, 210.0, 12.0);  // 5 m away, min 15 m
  TEST_ASSERT_FALSE(p.valid);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 210.0, p.az_deg);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 12.0, p.el_deg);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 5.0, p.slant_m);
}

void test_zero_distance_no_nan() {
  const Pointing p = enu_to_pointing(Enu{0, 0, 0}, 0.0, 33.0, 4.0);  // even with min 0
  TEST_ASSERT_FALSE(p.valid);
  TEST_ASSERT_FALSE(std::isnan(p.az_deg));
  TEST_ASSERT_FALSE(std::isnan(p.el_deg));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 33.0, p.az_deg);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_cardinal_directions);
  RUN_TEST(test_azimuth_across_north);
  RUN_TEST(test_elevation_and_distance);
  RUN_TEST(test_overhead_keeps_previous_azimuth);
  RUN_TEST(test_too_close_is_invalid_and_holds);
  RUN_TEST(test_zero_distance_no_nan);
  return UNITY_END();
}
