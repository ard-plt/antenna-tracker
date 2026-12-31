#include <unity.h>

#include <string.h>

#include <string>
#include <vector>

#include "stream_split.h"
#include "tracker_state.h"

using namespace trk;

void setUp() {}
void tearDown() {}

namespace {

constexpr uint8_t kPlane = 1;
constexpr uint8_t kGcs = 255;

std::vector<uint8_t> bytes_of(const mavlink_message_t& m) {
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];
  const uint16_t n = mavlink_msg_to_send_buffer(buf, &m);
  return std::vector<uint8_t>(buf, buf + n);
}

mavlink_message_t heartbeat(uint8_t sysid, uint8_t type, uint8_t autopilot, bool armed) {
  mavlink_message_t m;
  mavlink_msg_heartbeat_pack(sysid, 1, &m, type, autopilot,
                             armed ? MAV_MODE_FLAG_SAFETY_ARMED : 0, 0, MAV_STATE_ACTIVE);
  return m;
}

mavlink_message_t plane_hb(bool armed) {
  return heartbeat(kPlane, MAV_TYPE_FIXED_WING, MAV_AUTOPILOT_ARDUPILOTMEGA, armed);
}

mavlink_message_t gpi(uint8_t sysid, double lat, double lon, double alt_amsl, double rel_alt,
                      double vn = 0, double ve = 0, double vd = 0) {
  mavlink_message_t m;
  mavlink_msg_global_position_int_pack(
      sysid, 1, &m, 1000, static_cast<int32_t>(lat * 1e7), static_cast<int32_t>(lon * 1e7),
      static_cast<int32_t>(alt_amsl * 1000), static_cast<int32_t>(rel_alt * 1000),
      static_cast<int16_t>(vn * 100), static_cast<int16_t>(ve * 100),
      static_cast<int16_t>(vd * 100), 0);
  return m;
}

mavlink_message_t home(uint8_t sysid, double lat, double lon, double alt_amsl) {
  mavlink_message_t m;
  const float q[4] = {1, 0, 0, 0};
  mavlink_msg_home_position_pack(sysid, 1, &m, static_cast<int32_t>(lat * 1e7),
                                 static_cast<int32_t>(lon * 1e7),
                                 static_cast<int32_t>(alt_amsl * 1000), 0, 0, 0, q, 0, 0, 0, 0);
  return m;
}

TrackerParams params() { return TrackerParams{15.0, 0, 3000, 1.5, 0, false}; }

struct Collected {
  std::vector<uint32_t> msgids;
  std::vector<std::string> lines;
  int overflows = 0;
};

void feed_all(StreamSplitter& s, const std::vector<uint8_t>& in, Collected& c) {
  for (uint8_t b : in) {
    switch (s.feed(b)) {
      case StreamSplitter::Event::kMavlink: c.msgids.push_back(s.message().msgid); break;
      case StreamSplitter::Event::kTextLine: c.lines.push_back(s.line()); break;
      case StreamSplitter::Event::kTextOverflow: ++c.overflows; break;
      default: break;
    }
  }
}

void append(std::vector<uint8_t>& v, const std::vector<uint8_t>& w) { v.insert(v.end(), w.begin(), w.end()); }
void append(std::vector<uint8_t>& v, const char* s) { v.insert(v.end(), s, s + strlen(s)); }

}  // namespace

// ---------- StreamSplitter ----------

void test_split_mavlink_and_text() {
  StreamSplitter s;
  Collected c;
  std::vector<uint8_t> in;
  append(in, "status\r\n");
  append(in, bytes_of(plane_hb(false)));
  append(in, "goto 10 5\n");
  append(in, bytes_of(gpi(kPlane, 40.0, 30.0, 200, 100)));
  append(in, bytes_of(gpi(kPlane, 40.0, 30.0, 200, 100)));  // back to back
  append(in, "track\n");
  feed_all(s, in, c);
  TEST_ASSERT_EQUAL(3, c.msgids.size());
  TEST_ASSERT_EQUAL_UINT32(MAVLINK_MSG_ID_HEARTBEAT, c.msgids[0]);
  TEST_ASSERT_EQUAL_UINT32(MAVLINK_MSG_ID_GLOBAL_POSITION_INT, c.msgids[1]);
  TEST_ASSERT_EQUAL(3, c.lines.size());
  TEST_ASSERT_EQUAL_STRING("status", c.lines[0].c_str());
  TEST_ASSERT_EQUAL_STRING("goto 10 5", c.lines[1].c_str());
  TEST_ASSERT_EQUAL_STRING("track", c.lines[2].c_str());
}

void test_mavlink_payload_never_leaks_into_text() {
  // A frame full of printable bytes and a newline-valued byte must not create text.
  StreamSplitter s;
  Collected c;
  mavlink_message_t m;
  char text[MAVLINK_MSG_STATUSTEXT_FIELD_TEXT_LEN] = "hello\nworld goto 1 2";  // pack copies all 50
  mavlink_msg_statustext_pack(kPlane, 1, &m, MAV_SEVERITY_INFO, text, 0, 0);
  std::vector<uint8_t> in;
  for (int i = 0; i < 5; ++i) append(in, bytes_of(m));
  feed_all(s, in, c);
  TEST_ASSERT_EQUAL(5, c.msgids.size());
  TEST_ASSERT_EQUAL(0, c.lines.size());
}

void test_corrupt_frame_counts_crc_and_recovers() {
  StreamSplitter s;
  Collected c;
  std::vector<uint8_t> bad = bytes_of(plane_hb(false));
  bad[bad.size() - 1] ^= 0x55;  // break the CRC
  std::vector<uint8_t> in = bad;
  append(in, bytes_of(plane_hb(true)));
  append(in, "status\n");
  feed_all(s, in, c);
  TEST_ASSERT_EQUAL(1, c.msgids.size());
  TEST_ASSERT_EQUAL_UINT32(1, s.crc_errors());
  TEST_ASSERT_EQUAL(1, c.lines.size());
}

void test_noise_and_long_lines_dropped() {
  StreamSplitter s;
  Collected c;
  std::vector<uint8_t> in;
  append(in, "sta");
  in.push_back(0x01);  // noise in the middle of a line
  append(in, "tus\n");
  std::string longline(200, 'x');
  append(in, longline.c_str());
  append(in, "\nhelp\n");
  feed_all(s, in, c);
  TEST_ASSERT_EQUAL(1, c.overflows);
  TEST_ASSERT_EQUAL(1, c.lines.size());
  TEST_ASSERT_EQUAL_STRING("help", c.lines[0].c_str());
}

// ---------- TrackerState ----------

void test_ignores_gcs_heartbeat_and_locks_to_vehicle() {
  TrackerState t(params());
  t.on_message(heartbeat(kGcs, MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, false), 0);
  TEST_ASSERT_EQUAL_UINT8(0, t.vehicle_sysid());
  t.on_message(plane_hb(false), 10);
  TEST_ASSERT_EQUAL_UINT8(kPlane, t.vehicle_sysid());
  // A second vehicle does not steal the lock.
  t.on_message(heartbeat(7, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_ARDUPILOTMEGA, true), 20);
  TEST_ASSERT_EQUAL_UINT8(kPlane, t.vehicle_sysid());
  TEST_ASSERT_FALSE(t.armed());
}

void test_target_sysid_param() {
  TrackerParams p = params();
  p.target_sysid = 7;
  TrackerState t(p);
  t.on_message(plane_hb(false), 0);
  TEST_ASSERT_EQUAL_UINT8(0, t.vehicle_sysid());
  t.on_message(heartbeat(7, MAV_TYPE_FIXED_WING, MAV_AUTOPILOT_ARDUPILOTMEGA, false), 0);
  TEST_ASSERT_EQUAL_UINT8(7, t.vehicle_sysid());
}

void test_waits_for_origin_and_fix() {
  TrackerState t(params());
  TrackOutput o = t.update(0);
  TEST_ASSERT_FALSE(o.have_fix);
  TEST_ASSERT_TRUE(o.origin == OriginSource::kNone);
  t.on_message(plane_hb(true), 0);  // armed from the start: no parked position
  t.on_message(gpi(kPlane, 40.01, 30.0, 300, 200), 100);
  o = t.update(100);
  TEST_ASSERT_TRUE(o.have_fix);
  TEST_ASSERT_TRUE(o.origin == OriginSource::kNone);
}

void test_home_position_gives_az_el() {
  TrackerState t(params());
  t.on_message(plane_hb(true), 0);
  t.on_message(home(kPlane, 40.0, 30.0, 100.0), 0);
  // 1110 m north, 200 m above home -> ~198.5 m above the 1.5 m antenna
  t.on_message(gpi(kPlane, 40.01, 30.0, 300.0, 200.0), 1000);
  const TrackOutput o = t.update(1000);
  TEST_ASSERT_TRUE(o.origin == OriginSource::kHome);
  TEST_ASSERT_TRUE(o.state == PredictState::kTrack);
  TEST_ASSERT_TRUE(o.pointing.valid);
  TEST_ASSERT_DOUBLE_WITHIN(0.01, 0.0, wrap_180(o.pointing.az_deg));
  TEST_ASSERT_DOUBLE_WITHIN(0.02, 10.13, o.pointing.el_deg);  // atan2(198.5, 1110.4)
  TEST_ASSERT_DOUBLE_WITHIN(1.0, 1128.0, o.pointing.slant_m);
}

void test_parked_position_used_without_home() {
  TrackerState t(params());
  t.on_message(plane_hb(false), 0);
  t.on_message(gpi(kPlane, 40.0, 30.0, 100.0, 0.0), 0);  // parked, disarmed
  t.on_message(plane_hb(true), 500);
  t.on_message(gpi(kPlane, 40.0, 30.01, 150.0, 50.0), 1000);  // flying east, parked spot frozen
  const TrackOutput o = t.update(1000);
  TEST_ASSERT_TRUE(o.origin == OriginSource::kParked);
  TEST_ASSERT_DOUBLE_WITHIN(0.05, 90.0, o.pointing.az_deg);
  // HOME_POSITION then wins over the parked spot, manual wins over both.
  t.on_message(home(kPlane, 40.0, 30.02, 100.0), 1100);
  TEST_ASSERT_TRUE(t.update(1100).origin == OriginSource::kHome);
  TEST_ASSERT_DOUBLE_WITHIN(0.05, 270.0, t.update(1100).pointing.az_deg);
  t.set_manual_origin(39.99, 30.01, 101.5);
  const TrackOutput m = t.update(1100);
  TEST_ASSERT_TRUE(m.origin == OriginSource::kManual);
  TEST_ASSERT_DOUBLE_WITHIN(0.05, 0.0, wrap_180(m.pointing.az_deg));
}

void test_other_system_and_null_fix_ignored() {
  TrackerState t(params());
  t.on_message(plane_hb(true), 0);
  t.on_message(home(kPlane, 40.0, 30.0, 100.0), 0);
  t.on_message(gpi(9, 40.01, 30.0, 300, 200), 0);  // not our aircraft
  TEST_ASSERT_FALSE(t.update(0).have_fix);
  t.on_message(gpi(kPlane, 0.0, 0.0, 0, 0), 0);    // no GPS yet
  TEST_ASSERT_FALSE(t.update(0).have_fix);
}

void test_lead_and_hold() {
  TrackerParams p = params();
  p.latency_ms = 500;
  TrackerState t(p);
  t.on_message(plane_hb(true), 0);
  t.on_message(home(kPlane, 40.0, 30.0, 98.5), 0);  // antenna at 100 m
  // 1000 m north, same height, flying east 40 m/s
  t.on_message(gpi(kPlane, 40.0 + 1000.0 / 111034.0, 30.0, 100.0, 1.5, 0, 40.0, 0), 1000);
  // age 500 + latency 500 -> 40 m east -> az = atan(40/1000) = 2.29 deg
  TrackOutput o = t.update(1500);
  TEST_ASSERT_DOUBLE_WITHIN(0.05, 2.29, o.pointing.az_deg);
  o = t.update(1000 + 3001);
  TEST_ASSERT_TRUE(o.state == PredictState::kHold);
  TEST_ASSERT_EQUAL_UINT32(3001, o.age_ms);
  TEST_ASSERT_DOUBLE_WITHIN(0.05, 2.29, o.pointing.az_deg);  // holds last good pointing
  TEST_ASSERT_FALSE(o.pointing.valid);
}

// The same right-hand turn into a 2 s gap, with and without turn prediction.
void test_turn_prediction_follows_turn_in_dropout() {
  constexpr double kV = 22.0, kW = 0.3, kR = kV / kW, kMLat = 111034.0, kMLon = 85394.0;
  double err[2];
  for (int on = 0; on < 2; ++on) {
    TrackerParams p = params();
    p.turn_predict = on == 1;
    TrackerState t(p);
    t.on_message(plane_hb(true), 0);
    t.on_message(home(kPlane, 40.0, 30.0, 100.0), 0);
    double a = 0.0;
    for (int i = 0; i <= 25; ++i) {
      a = kW * i * 0.2 - 1.5;  // heading north at the last fix: the turn goes sideways
      mavlink_message_t m = gpi(kPlane, 40.0 + (300.0 + kR * sin(a)) / kMLat,
                                30.0 + kR * (1.0 - cos(a)) / kMLon, 200.0, 100.0, kV * cos(a),
                                kV * sin(a), 0.0);
      t.on_message(m, 1000 + i * 200);
    }
    a += kW * 2.0;
    const double truth = atan2(kR * (1.0 - cos(a)), 300.0 + kR * sin(a)) * kDegPerRad;
    const TrackOutput o = t.update(6000 + 2000);
    TEST_ASSERT_TRUE(o.state == PredictState::kTrack);
    err[on] = fabs(wrap_180(o.pointing.az_deg - truth));
  }
  TEST_ASSERT_TRUE(err[0] > 1.0);
  TEST_ASSERT_TRUE(err[1] < err[0] / 2.0);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_split_mavlink_and_text);
  RUN_TEST(test_mavlink_payload_never_leaks_into_text);
  RUN_TEST(test_corrupt_frame_counts_crc_and_recovers);
  RUN_TEST(test_noise_and_long_lines_dropped);
  RUN_TEST(test_ignores_gcs_heartbeat_and_locks_to_vehicle);
  RUN_TEST(test_target_sysid_param);
  RUN_TEST(test_waits_for_origin_and_fix);
  RUN_TEST(test_home_position_gives_az_el);
  RUN_TEST(test_parked_position_used_without_home);
  RUN_TEST(test_other_system_and_null_fix_ignored);
  RUN_TEST(test_lead_and_hold);
  RUN_TEST(test_turn_prediction_follows_turn_in_dropout);
  return UNITY_END();
}
