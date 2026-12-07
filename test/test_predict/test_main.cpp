#include <unity.h>

#include "predict.h"

using namespace trk;

void setUp() {}
void tearDown() {}

static EnuFix fix_at(uint32_t t_ms) {
  // 1 km north, flying east at 20 m/s, climbing 2 m/s
  return EnuFix{{0.0, 1000.0, 100.0}, 20.0, 0.0, 2.0, t_ms};
}

void test_lead_uses_age_plus_latency() {
  const Prediction p = predict(fix_at(10000), 10500, 250, 3000);
  TEST_ASSERT_TRUE(p.state == PredictState::kTrack);
  TEST_ASSERT_EQUAL_UINT32(500, p.age_ms);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 20.0 * 0.75, p.pos.e_m);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 1000.0, p.pos.n_m);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 100.0 + 2.0 * 0.75, p.pos.u_m);
}

void test_fresh_fix_still_leads_by_latency() {
  const Prediction p = predict(fix_at(10000), 10000, 250, 3000);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 5.0, p.pos.e_m);
}

void test_dead_reckon_limit_then_hold() {
  TEST_ASSERT_TRUE(predict(fix_at(10000), 13000, 250, 3000).state == PredictState::kTrack);
  const Prediction p = predict(fix_at(10000), 13001, 250, 3000);
  TEST_ASSERT_TRUE(p.state == PredictState::kHold);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, p.pos.e_m);  // last fix, not extrapolated
}

void test_millis_wraparound() {
  const Prediction p = predict(fix_at(0xFFFFFF00u), 0x00000064u, 0, 3000);  // 356 ms later
  TEST_ASSERT_TRUE(p.state == PredictState::kTrack);
  TEST_ASSERT_EQUAL_UINT32(356, p.age_ms);
}

void test_future_timestamp_holds() {
  const Prediction p = predict(fix_at(10000), 9000, 250, 3000);
  TEST_ASSERT_TRUE(p.state == PredictState::kHold);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_lead_uses_age_plus_latency);
  RUN_TEST(test_fresh_fix_still_leads_by_latency);
  RUN_TEST(test_dead_reckon_limit_then_hold);
  RUN_TEST(test_millis_wraparound);
  RUN_TEST(test_future_timestamp_holds);
  return UNITY_END();
}
