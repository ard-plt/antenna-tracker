#include <unity.h>

#include <cstring>

#include "console.h"

using namespace trk;

void setUp() {}
void tearDown() {}

void test_simple_commands() {
  TEST_ASSERT_TRUE(parse_command("status").type == CmdType::kStatus);
  TEST_ASSERT_TRUE(parse_command("  HOME\r\n").type == CmdType::kHome);
  TEST_ASSERT_TRUE(parse_command("zero").type == CmdType::kZero);
  TEST_ASSERT_TRUE(parse_command("track").type == CmdType::kTrack);
  TEST_ASSERT_TRUE(parse_command("Stop").type == CmdType::kStop);
  TEST_ASSERT_TRUE(parse_command("save").type == CmdType::kSave);
  TEST_ASSERT_TRUE(parse_command("help").type == CmdType::kHelp);
  TEST_ASSERT_TRUE(parse_command("config").type == CmdType::kConfig);
  TEST_ASSERT_TRUE(parse_command("Defaults").type == CmdType::kDefaults);
  TEST_ASSERT_TRUE(parse_command("trackerpos clear").type == CmdType::kTrackerPosClear);
  TEST_ASSERT_TRUE(parse_command("trackerpos clear 1").type == CmdType::kError);
}

void test_empty_lines() {
  TEST_ASSERT_TRUE(parse_command("").type == CmdType::kEmpty);
  TEST_ASSERT_TRUE(parse_command(" \t\r\n").type == CmdType::kEmpty);
  TEST_ASSERT_TRUE(parse_command(nullptr).type == CmdType::kEmpty);
}

void test_north() {
  Command c = parse_command("north 12.5");
  TEST_ASSERT_TRUE(c.type == CmdType::kNorth);
  TEST_ASSERT_DOUBLE_WITHIN(1e-12, 12.5, c.args[0]);
  TEST_ASSERT_TRUE(parse_command("north 360").type == CmdType::kError);
  TEST_ASSERT_TRUE(parse_command("north -1").type == CmdType::kError);
  TEST_ASSERT_TRUE(parse_command("north").type == CmdType::kError);
}

void test_trackerpos() {
  Command c = parse_command("trackerpos 40.123456 -29.5 812");
  TEST_ASSERT_TRUE(c.type == CmdType::kTrackerPos);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 40.123456, c.args[0]);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, -29.5, c.args[1]);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 812.0, c.args[2]);
  TEST_ASSERT_TRUE(parse_command("trackerpos 91 0 0").type == CmdType::kError);
  TEST_ASSERT_TRUE(parse_command("trackerpos 0 181 0").type == CmdType::kError);
  TEST_ASSERT_TRUE(parse_command("trackerpos 1 2").type == CmdType::kError);
}

void test_goto() {
  Command c = parse_command("goto 270 15");
  TEST_ASSERT_TRUE(c.type == CmdType::kGoto);
  TEST_ASSERT_DOUBLE_WITHIN(1e-12, 270.0, c.args[0]);
  TEST_ASSERT_DOUBLE_WITHIN(1e-12, 15.0, c.args[1]);
  TEST_ASSERT_TRUE(parse_command("goto 10 95").type == CmdType::kError);
  TEST_ASSERT_TRUE(parse_command("goto 10 abc").type == CmdType::kError);
  TEST_ASSERT_TRUE(parse_command("goto 10 5x").type == CmdType::kError);
  TEST_ASSERT_TRUE(parse_command("goto 10 nan").type == CmdType::kError);
}

void test_set() {
  Command c = parse_command("set LATENCY_MS 300");
  TEST_ASSERT_TRUE(c.type == CmdType::kSet);
  TEST_ASSERT_EQUAL_STRING("latency_ms", c.key);
  TEST_ASSERT_DOUBLE_WITHIN(1e-12, 300.0, c.args[0]);
  TEST_ASSERT_TRUE(parse_command("set latency_ms").type == CmdType::kError);
  TEST_ASSERT_TRUE(parse_command("set a_very_long_key_name_over_limit 1").type == CmdType::kError);
}

void test_errors() {
  Command c = parse_command("fly");
  TEST_ASSERT_TRUE(c.type == CmdType::kError);
  TEST_ASSERT_NOT_NULL(c.error);
  TEST_ASSERT_TRUE(parse_command("status now").type == CmdType::kError);
  TEST_ASSERT_TRUE(parse_command("goto 1 2 3 4 5 6").type == CmdType::kError);
  char longline[200];
  std::memset(longline, 'x', sizeof(longline) - 1);
  longline[sizeof(longline) - 1] = '\0';
  TEST_ASSERT_TRUE(parse_command(longline).type == CmdType::kError);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_simple_commands);
  RUN_TEST(test_empty_lines);
  RUN_TEST(test_north);
  RUN_TEST(test_trackerpos);
  RUN_TEST(test_goto);
  RUN_TEST(test_set);
  RUN_TEST(test_errors);
  return UNITY_END();
}
