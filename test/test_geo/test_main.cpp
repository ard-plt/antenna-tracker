// Reference values computed independently in Python (WGS84 ECEF -> ENU).
#include <unity.h>

#include <cmath>

#include "geo.h"
#include "pointing.h"

using namespace trk;

void setUp() {}
void tearDown() {}

namespace {

struct Case {
  GeoPoint origin, target;
  double az_deg, el_deg, slant_m;  // exact reference
};

const Case kCases[] = {
    {{40.0, 30.0, 100.0}, {40.01, 30.0, 200.0}, 0.0000, 5.1412, 1114.8674},      // 1.1 km N, climbing
    {{40.0, 30.0, 100.0}, {40.0, 30.02, 100.0}, 89.9936, -0.0077, 1707.9039},    // 1.7 km E, same alt
    {{40.0, 30.0, 100.0}, {39.9, 29.85, 400.0}, 229.1489, 0.9372, 16961.9802},   // 17 km SW
    {{40.0, 30.0, 100.0}, {40.12, 30.15, 150.0}, 43.7972, 0.0720, 18475.3207},   // 18.5 km NE, low
    {{0.0, 179.999, 0.0}, {0.0, -179.999, 50.0}, 90.0000, 12.6564, 228.1852},    // across +/-180
    {{-33.9, 151.2, 20.0}, {-33.85, 151.25, 520.0}, 39.8458, 3.9277, 7239.6427}, // southern hemisphere
};

double az_err(double a, double b) {
  double d = std::fmod(std::fabs(a - b), 360.0);
  return d > 180.0 ? 360.0 - d : d;
}

}  // namespace

void test_against_exact_reference() {
  for (const Case& c : kCases) {
    const Enu enu = geo_to_enu(c.origin, c.target);
    const Pointing p = enu_to_pointing(enu, 1.0, 0.0, 0.0);
    TEST_ASSERT_TRUE(p.valid);
    // Reference is rounded to 4 decimals / 0.1 mm.
    TEST_ASSERT_TRUE_MESSAGE(az_err(p.az_deg, c.az_deg) < 1e-3, "azimuth");
    TEST_ASSERT_DOUBLE_WITHIN(1e-3, c.el_deg, p.el_deg);
    TEST_ASSERT_DOUBLE_WITHIN(0.01, c.slant_m, p.slant_m);
  }
}

void test_same_point_is_zero() {
  const GeoPoint o{41.0, 29.0, 50.0};
  const Enu e = geo_to_enu(o, o);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, e.e_m);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, e.n_m);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, e.u_m);
}

void test_curvature_drop_at_20km() {
  // Same altitude, 20 km away: the target sits ~31 m below the tangent plane.
  const GeoPoint o{40.0, 30.0, 0.0};
  const GeoPoint t = enu_to_geo(o, Enu{0.0, 20000.0, 0.0});
  const Enu e = geo_to_enu(o, GeoPoint{t.lat_deg, t.lon_deg, 0.0});
  TEST_ASSERT_DOUBLE_WITHIN(1.0, -31.4, e.u_m);
}

void test_pole_and_dateline_no_nan() {
  const GeoPoint pole{89.9999, 0.0, 0.0};
  const Enu e = geo_to_enu(pole, GeoPoint{89.99, 120.0, 100.0});
  TEST_ASSERT_FALSE(std::isnan(e.e_m) || std::isnan(e.n_m) || std::isnan(e.u_m));
  const GeoPoint g = enu_to_geo(GeoPoint{10.0, 179.9999, 0.0}, Enu{5000.0, 0.0, 0.0});
  TEST_ASSERT_TRUE(g.lon_deg >= -180.0 && g.lon_deg <= 180.0);
  TEST_ASSERT_TRUE(g.lon_deg < 0.0);  // crossed the dateline
}

void test_round_trip() {
  const GeoPoint o{40.0, 30.0, 100.0};
  const Enu ins[] = {{-7300.0, 4200.0, 350.0}, {0.0, 0.0, 0.0}, {15000.0, -12000.0, -40.0}};
  for (const Enu& in : ins) {
    const Enu out = geo_to_enu(o, enu_to_geo(o, in));
    TEST_ASSERT_DOUBLE_WITHIN(1e-3, in.e_m, out.e_m);
    TEST_ASSERT_DOUBLE_WITHIN(1e-3, in.n_m, out.n_m);
    TEST_ASSERT_DOUBLE_WITHIN(1e-3, in.u_m, out.u_m);
  }
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_against_exact_reference);
  RUN_TEST(test_same_point_is_zero);
  RUN_TEST(test_curvature_drop_at_20km);
  RUN_TEST(test_round_trip);
  RUN_TEST(test_pole_and_dateline_no_nan);
  return UNITY_END();
}
