#include <unity.h>

#include <cmath>
#include <initializer_list>

#include "angles.h"
#include "turn_filter.h"

using namespace trk;

void setUp() {}
void tearDown() {}

namespace {
constexpr double kV = 22.0;

// Fly a constant turn (clockwise positive) from north, 5 Hz, and return the last fix.
EnuFix fly(TurnFilter& f, double w, int n, uint32_t boot0 = 5000, uint32_t rx0 = 90000) {
  EnuFix fix{};
  for (int i = 0; i <= n; ++i) {
    const double t = i * 0.2, a = w * t;
    const double r = w != 0.0 ? kV / w : 0.0;
    fix.pos = w != 0.0 ? Enu{r * (1 - std::cos(a)), r * std::sin(a), 100.0} : Enu{0.0, kV * t, 100.0};
    fix.ve_mps = kV * std::sin(a);
    fix.vn_mps = kV * std::cos(a);
    fix.vu_mps = 2.0;
    fix.t_ms = rx0 + i * 200;
    f.update(fix.ve_mps, fix.vn_mps, boot0 + i * 200, fix.t_ms);
  }
  return fix;
}

double error_after(const EnuFix& fix, const Prediction& p, double w, double lead_s) {
  const double a0 = std::atan2(fix.ve_mps, fix.vn_mps), a1 = a0 + w * lead_s, r = kV / w;
  const double e = fix.pos.e_m + r * (std::cos(a0) - std::cos(a1));
  const double n = fix.pos.n_m + r * (std::sin(a1) - std::sin(a0));
  return std::hypot(p.pos.e_m - e, p.pos.n_m - n);
}
}  // namespace

void test_learns_turn_rate_both_ways() {
  for (double w : {0.3, -0.3}) {
    TurnFilter f;
    fly(f, w, 25);
    TEST_ASSERT_DOUBLE_WITHIN(0.02, w, f.turn_rate_rad_s());
  }
}

void test_follows_the_turn_better_than_straight() {
  for (double w : {0.3, -0.3}) {
    TurnFilter f;
    const EnuFix fix = fly(f, w, 25);
    const uint32_t now = fix.t_ms + 2000;
    const double turn = error_after(fix, predict_turn(fix, f, now, 250, 3000), w, 2.25);
    const double line = error_after(fix, predict(fix, now, 250, 3000), w, 2.25);
    TEST_ASSERT_TRUE(line > 15.0);
    TEST_ASSERT_TRUE(turn < line / 3.0);
  }
}

void test_straight_flight_same_as_predict() {
  TurnFilter f;
  const EnuFix fix = fly(f, 0.0, 25);
  const Prediction a = predict_turn(fix, f, fix.t_ms + 1000, 250, 3000);
  const Prediction b = predict(fix, fix.t_ms + 1000, 250, 3000);
  TEST_ASSERT_DOUBLE_WITHIN(1e-6, b.pos.e_m, a.pos.e_m);
  TEST_ASSERT_DOUBLE_WITHIN(1e-6, b.pos.n_m, a.pos.n_m);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, b.pos.u_m, a.pos.u_m);
}

void test_hold_and_empty_filter_same_as_predict() {
  TurnFilter f;
  const EnuFix fix = fly(f, 0.3, 25);
  const Prediction h = predict_turn(fix, f, fix.t_ms + 3001, 250, 3000);
  TEST_ASSERT_TRUE(h.state == PredictState::kHold);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, fix.pos.e_m, h.pos.e_m);
  f.reset();
  const Prediction a = predict_turn(fix, f, fix.t_ms + 500, 250, 3000);
  const Prediction b = predict(fix, fix.t_ms + 500, 250, 3000);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, b.pos.e_m, a.pos.e_m);
}

void test_link_jitter_uses_sender_clock() {
  TurnFilter f;
  for (int i = 0; i <= 40; ++i) {  // every other message 150 ms late
    const double a = 0.3 * i * 0.2;
    f.update(kV * std::sin(a), kV * std::cos(a), 1000 + i * 200, 1000 + i * 200 + (i % 2) * 150);
  }
  TEST_ASSERT_DOUBLE_WITHIN(0.02, 0.3, f.turn_rate_rad_s());
}

void test_clock_wrap_and_frozen_sender_clock() {
  TurnFilter f;
  fly(f, 0.3, 25, 0xFFFFF800u, 0xFFFFFA00u);  // both clocks wrap on the way
  TEST_ASSERT_DOUBLE_WITHIN(0.02, 0.3, f.turn_rate_rad_s());
  TurnFilter g;
  for (int i = 0; i <= 25; ++i) g.update(kV * std::sin(0.06 * i), kV * std::cos(0.06 * i), 0, i * 200);
  TEST_ASSERT_DOUBLE_WITHIN(0.02, 0.3, g.turn_rate_rad_s());
}

void test_starts_over_on_source_change_gap_and_glitch() {
  const uint32_t rx = 90000 + 25 * 200;
  TurnFilter f;
  EnuFix x = fly(f, 0.3, 25);
  f.update(x.ve_mps, x.vn_mps, 4000000, rx + 200);  // other radio, other clock
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, f.turn_rate_rad_s());
  x = fly(f, 0.3, 25);
  f.update(x.ve_mps, x.vn_mps, 5000 + 25 * 200 + 8000, rx + 8000);  // 8 s without messages
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, f.turn_rate_rad_s());
  x = fly(f, 0.3, 25);
  f.update(90.0, 0.0, 5000 + 26 * 200, rx + 200);  // GPS velocity spike
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, f.turn_rate_rad_s());
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 90.0, f.ve_mps());
}

void test_parked_noise_gives_no_turn() {
  TurnFilter f;
  for (int i = 0; i < 200; ++i) {
    f.update(0.4 * std::sin(i * 1.7), 0.4 * std::cos(i * 2.3), i * 200, i * 200);
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, f.turn_rate_rad_s());
  }
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_learns_turn_rate_both_ways);
  RUN_TEST(test_follows_the_turn_better_than_straight);
  RUN_TEST(test_straight_flight_same_as_predict);
  RUN_TEST(test_hold_and_empty_filter_same_as_predict);
  RUN_TEST(test_link_jitter_uses_sender_clock);
  RUN_TEST(test_clock_wrap_and_frozen_sender_clock);
  RUN_TEST(test_starts_over_on_source_change_gap_and_glitch);
  RUN_TEST(test_parked_noise_gives_no_turn);
  return UNITY_END();
}
