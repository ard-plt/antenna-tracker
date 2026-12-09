#include "console.h"

#include <cmath>
#include <cstdlib>
#include <cstring>

namespace trk {
namespace {

constexpr size_t kMaxTokens = 5;
constexpr size_t kTokenMax = 32;

bool is_space(char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n'; }

char lower(char c) { return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c; }

struct Tokens {
  char tok[kMaxTokens][kTokenMax];
  size_t count;
  bool too_many;
  bool too_long;
};

Tokens tokenize(const char* line) {
  Tokens t{};
  const char* p = line;
  while (*p) {
    while (*p && is_space(*p)) ++p;
    if (!*p) break;
    if (t.count == kMaxTokens) { t.too_many = true; break; }
    size_t n = 0;
    while (*p && !is_space(*p)) {
      if (n + 1 < kTokenMax) t.tok[t.count][n++] = lower(*p);
      else t.too_long = true;
      ++p;
    }
    t.tok[t.count][n] = '\0';
    ++t.count;
  }
  return t;
}

bool parse_number(const char* s, double* out) {
  char* end = nullptr;
  const double v = std::strtod(s, &end);
  if (end == s || *end != '\0' || !std::isfinite(v)) return false;
  *out = v;
  return true;
}

Command make(CmdType type) {
  Command c{};
  c.type = type;
  return c;
}

Command fail(const char* msg) {
  Command c = make(CmdType::kError);
  c.error = msg;
  return c;
}

struct Simple { const char* word; CmdType type; };
constexpr Simple kSimple[] = {
    {"status", CmdType::kStatus}, {"home", CmdType::kHome},
    {"zero", CmdType::kZero},     {"track", CmdType::kTrack},
    {"stop", CmdType::kStop},     {"save", CmdType::kSave},
    {"help", CmdType::kHelp},     {"config", CmdType::kConfig},
    {"defaults", CmdType::kDefaults},
};

}  // namespace

Command parse_command(const char* line) {
  if (line == nullptr) return make(CmdType::kEmpty);
  const Tokens t = tokenize(line);
  if (t.count == 0) return make(CmdType::kEmpty);
  if (t.too_long) return fail("word too long");
  if (t.too_many) return fail("too many arguments");

  const char* cmd = t.tok[0];
  const size_t nargs = t.count - 1;

  for (const Simple& s : kSimple) {
    if (std::strcmp(cmd, s.word) == 0) {
      if (nargs != 0) return fail("takes no arguments");
      return make(s.type);
    }
  }

  if (std::strcmp(cmd, "north") == 0) {
    if (nargs != 1) return fail("usage: north <deg>");
    Command c = make(CmdType::kNorth);
    if (!parse_number(t.tok[1], &c.args[0])) return fail("north: bad number");
    if (c.args[0] < 0.0 || c.args[0] >= 360.0) return fail("north: 0 <= deg < 360");
    return c;
  }

  if (std::strcmp(cmd, "trackerpos") == 0) {
    if (nargs == 1 && std::strcmp(t.tok[1], "clear") == 0) return make(CmdType::kTrackerPosClear);
    if (nargs != 3) return fail("usage: trackerpos <lat> <lon> <alt_m>");
    Command c = make(CmdType::kTrackerPos);
    for (size_t i = 0; i < 3; ++i) {
      if (!parse_number(t.tok[i + 1], &c.args[i])) return fail("trackerpos: bad number");
    }
    if (std::fabs(c.args[0]) > 90.0) return fail("trackerpos: lat out of range");
    if (std::fabs(c.args[1]) > 180.0) return fail("trackerpos: lon out of range");
    return c;
  }

  if (std::strcmp(cmd, "goto") == 0) {
    if (nargs != 2) return fail("usage: goto <az_deg> <el_deg>");
    Command c = make(CmdType::kGoto);
    for (size_t i = 0; i < 2; ++i) {
      if (!parse_number(t.tok[i + 1], &c.args[i])) return fail("goto: bad number");
    }
    if (c.args[1] < -90.0 || c.args[1] > 90.0) return fail("goto: el out of range");
    return c;
  }

  if (std::strcmp(cmd, "set") == 0) {
    if (nargs != 2) return fail("usage: set <key> <value>");
    if (std::strlen(t.tok[1]) >= kCmdKeyMax) return fail("set: key too long");
    Command c = make(CmdType::kSet);
    std::strcpy(c.key, t.tok[1]);
    if (!parse_number(t.tok[2], &c.args[0])) return fail("set: bad number");
    return c;
  }

  return fail("unknown command (try help)");
}

}  // namespace trk
