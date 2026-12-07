// Antenna tracker firmware - Phase 0 skeleton.
// Non-blocking loop, LED heartbeat, 1 Hz status line, serial console (parse only).
// Motors stay disabled (EN high) until homing exists (Phase 3).
#include <Arduino.h>

#include "config.h"
#include "pins.h"
#include "tracker_math.h"

namespace {

enum class Mode { kBoot, kUnhomed, kHoming, kIdle, kTracking, kHold, kFault };

const char* mode_name(Mode m) {
  switch (m) {
    case Mode::kBoot: return "BOOT";
    case Mode::kUnhomed: return "UNHOMED";
    case Mode::kHoming: return "HOMING";
    case Mode::kIdle: return "IDLE";
    case Mode::kTracking: return "TRACKING";
    case Mode::kHold: return "HOLD";
    case Mode::kFault: return "FAULT";
  }
  return "?";
}

Mode g_mode = Mode::kBoot;
uint32_t g_last_status_ms = 0;
uint32_t g_loops_since_status = 0;

// ---- console (line assembly, non-blocking) ----
constexpr size_t kLineMax = 96;
char g_line[kLineMax];
size_t g_line_len = 0;
bool g_line_overflow = false;

void handle_command(const trk::Command& c) {
  switch (c.type) {
    case trk::CmdType::kEmpty:
      return;
    case trk::CmdType::kError:
      Serial.printf("ERR %s\n", c.error);
      return;
    case trk::CmdType::kHelp:
      Serial.println("cmds: status home zero north trackerpos goto track stop set save");
      return;
    case trk::CmdType::kStatus:
      g_last_status_ms = 0;  // force a status line on the next loop
      return;
    default:
      // Parsed fine, but the module behind it is not written yet (Phase 3+).
      Serial.println("ERR not implemented yet");
      return;
  }
}

// Phase 0: every byte is console text. Phase 2 adds the MAVLink split
// (0xFD/0xFE start byte) on this same port.
void poll_console() {
  while (Serial.available() > 0) {
    const int ch = Serial.read();
    if (ch < 0) break;
    if (ch == '\n' || ch == '\r') {
      if (g_line_overflow) {
        Serial.println("ERR line too long");
      } else if (g_line_len > 0) {
        g_line[g_line_len] = '\0';
        handle_command(trk::parse_command(g_line));
      }
      g_line_len = 0;
      g_line_overflow = false;
    } else if (g_line_len + 1 < kLineMax) {
      g_line[g_line_len++] = static_cast<char>(ch);
    } else {
      g_line_overflow = true;
    }
  }
}

void update_led(uint32_t now_ms) {
  if (PIN_STATUS_LED < 0) return;
  // Short blink once per period; FAULT = fast blink.
  const uint32_t period = g_mode == Mode::kFault ? 200 : LED_HEARTBEAT_PERIOD_MS;
  const uint32_t on_ms = g_mode == Mode::kFault ? 100 : LED_HEARTBEAT_ON_MS;
  digitalWrite(PIN_STATUS_LED, (now_ms % period) < on_ms ? HIGH : LOW);
}

void update_status(uint32_t now_ms) {
  ++g_loops_since_status;
  if (g_last_status_ms != 0 && now_ms - g_last_status_ms < STATUS_PERIOD_MS) return;
  const uint32_t dt = g_last_status_ms == 0 ? 0 : now_ms - g_last_status_ms;
  const uint32_t loop_hz = dt ? g_loops_since_status * 1000u / dt : 0;
  // Keep it short: the laptop side shares this port with MAVLink later.
  Serial.printf("ST mode=%s up_s=%lu loop_hz=%lu motors=off\n", mode_name(g_mode),
                static_cast<unsigned long>(now_ms / 1000),
                static_cast<unsigned long>(loop_hz));
  g_last_status_ms = now_ms;
  g_loops_since_status = 0;
}

}  // namespace

void setup() {
  // Drivers disabled first, before anything else can glitch.
  pinMode(PIN_DRIVERS_EN, OUTPUT);
  digitalWrite(PIN_DRIVERS_EN, DRIVERS_DISABLE_LEVEL);

  if (PIN_STATUS_LED >= 0) pinMode(PIN_STATUS_LED, OUTPUT);
  pinMode(PIN_HALL_PAN, INPUT_PULLUP);
  pinMode(PIN_HALL_TILT, INPUT_PULLUP);

  Serial.begin(USB_BAUD);
  Serial.println("Antenna tracker - phase 0 skeleton");
  g_mode = Mode::kUnhomed;
}

void loop() {
  const uint32_t now_ms = millis();
  poll_console();
  update_led(now_ms);
  update_status(now_ms);
}
