// Serial console line parser. Pure C++, no Arduino, no heap.
//
// Commands (CLAUDE.md "Console"):
//   status | home | zero | track | stop | save | help
//   config                         list settings, defaults: back to config.h values
//   north <deg>                    azimuth that pan zero points at, [0, 360)
//   trackerpos <lat> <lon> <alt>   tracker position, deg / deg / m
//   trackerpos clear               forget it, use HOME_POSITION / parked spot again
//   goto <az_deg> <el_deg>
//   set <key> <value>              key validated later by the config module
// Words are case-insensitive, separated by spaces or tabs.
#pragma once

#include <stddef.h>

namespace trk {

enum class CmdType {
  kEmpty,  // blank line
  kError,  // see Command::error
  kStatus,
  kHome,   // run hall homing
  kZero,   // manual zero, no-hall fallback
  kTrack,
  kStop,
  kSave,
  kHelp,
  kConfig,
  kDefaults,
  kTrackerPosClear,
  kNorth,
  kTrackerPos,
  kGoto,
  kSet,
};

constexpr size_t kCmdKeyMax = 24;  // incl. terminator

struct Command {
  CmdType type;
  double args[3];        // numeric arguments, in order
  char key[kCmdKeyMax];  // `set` key, lower-case
  const char* error;     // static string, set when type == kError
};

// Parse one line (without or with trailing \r\n). Never reads past `line`'s
// terminator, never allocates.
Command parse_command(const char* line);

}  // namespace trk
