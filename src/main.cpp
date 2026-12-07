// Antenna tracker firmware - Phase 2: telemetry in, no motors.
// Non-blocking loop, LED heartbeat, 1 Hz status, 2 Hz az/el line, console.
// Motors stay disabled (EN high) until homing exists (Phase 3).
// The tracker only listens: nothing here ever sends MAVLink.
#include <Arduino.h>

#include "config.h"
#include "pins.h"
#include "stream_split.h"
#include "tracker_math.h"
#include "tracker_state.h"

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
uint32_t g_last_telem_ms = 0;
uint32_t g_loops_since_status = 0;
uint32_t g_msgs_since_status = 0;

trk::StreamSplitter g_usb;    // UART0: console text (+ MAVLink in USB mode)
trk::StreamSplitter g_tap;    // UART2: SiK tap (UART2 mode only)
trk::TrackerState g_tracker(trk::TrackerParams{
    MIN_TRACK_DIST_M, LINK_LATENCY_MS, DEADRECKON_MAX_MS, TRACKER_HEIGHT_M, TARGET_SYSID});

#if !defined(BOARD_ESP32S3)
HardwareSerial& g_tap_serial = Serial2;
#else
HardwareSerial& g_tap_serial = Serial1;
#endif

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
    case trk::CmdType::kTrackerPos:
      // Kept in RAM for now; saved to NVS in Phase 5.
      g_tracker.set_manual_origin(c.args[0], c.args[1], c.args[2]);
      Serial.printf("OK trackerpos %.7f %.7f %.1f\n", c.args[0], c.args[1], c.args[2]);
      return;
    default:
      // Parsed fine, but the module behind it is not written yet (Phase 3+).
      Serial.println("ERR not implemented yet");
      return;
  }
}

void poll_usb(uint32_t now_ms) {
  while (Serial.available() > 0) {
    const int ch = Serial.read();
    if (ch < 0) break;
    switch (g_usb.feed(static_cast<uint8_t>(ch))) {
      case trk::StreamSplitter::Event::kMavlink:
        if (POSITION_SOURCE == PositionSource::kUsb) {
          g_tracker.on_message(g_usb.message(), now_ms);
          ++g_msgs_since_status;
        }
        break;
      case trk::StreamSplitter::Event::kTextLine:
        handle_command(trk::parse_command(g_usb.line()));
        break;
      case trk::StreamSplitter::Event::kTextOverflow:
        Serial.println("ERR line too long");
        break;
      case trk::StreamSplitter::Event::kNone:
        break;
    }
  }
}

void poll_tap(uint32_t now_ms) {
  if (POSITION_SOURCE != PositionSource::kUart2) return;
  while (g_tap_serial.available() > 0) {
    const int ch = g_tap_serial.read();
    if (ch < 0) break;
    // Text on the radio line is ignored; only MAVLink counts.
    if (g_tap.feed(static_cast<uint8_t>(ch)) == trk::StreamSplitter::Event::kMavlink) {
      g_tracker.on_message(g_tap.message(), now_ms);
      ++g_msgs_since_status;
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

void print_telemetry(uint32_t now_ms) {
  if (now_ms - g_last_telem_ms < TELEM_PRINT_PERIOD_MS) return;
  g_last_telem_ms = now_ms;
  const trk::TrackOutput o = g_tracker.update(now_ms);
  if (!o.have_fix || o.origin == trk::OriginSource::kNone) {
    Serial.printf("TRK wait fix=%d src=%s sys=%u\n", o.have_fix ? 1 : 0,
                  trk::origin_source_name(o.origin), g_tracker.vehicle_sysid());
    return;
  }
  const char* st = o.state == trk::PredictState::kHold ? "HOLD"
                   : o.pointing.valid                  ? "TRACK"
                                                       : "NEAR";
  const double az_print = trk::az_for_print(o.pointing.az_deg, 0.1);
  Serial.printf("TRK az=%.1f el=%.1f d=%.0f age=%lu src=%s st=%s\n", az_print,
                o.pointing.el_deg, o.pointing.slant_m, static_cast<unsigned long>(o.age_ms),
                trk::origin_source_name(o.origin), st);
}

void update_status(uint32_t now_ms) {
  ++g_loops_since_status;
  if (g_last_status_ms != 0 && now_ms - g_last_status_ms < STATUS_PERIOD_MS) return;
  const uint32_t dt = g_last_status_ms == 0 ? 0 : now_ms - g_last_status_ms;
  const uint32_t loop_hz = dt ? g_loops_since_status * 1000u / dt : 0;
  const uint32_t msg_hz = dt ? g_msgs_since_status * 1000u / dt : 0;
  const bool hb_ok = g_tracker.have_heartbeat() && now_ms - g_tracker.last_heartbeat_ms() < 3000;
  // Keep it short: the laptop side shares this port with MAVLink.
  Serial.printf("ST mode=%s up_s=%lu loop_hz=%lu msg_hz=%lu hb=%d arm=%d crc_err=%lu motors=off\n",
                mode_name(g_mode), static_cast<unsigned long>(now_ms / 1000),
                static_cast<unsigned long>(loop_hz), static_cast<unsigned long>(msg_hz),
                hb_ok ? 1 : 0, g_tracker.armed() ? 1 : 0,
                static_cast<unsigned long>(g_usb.crc_errors() + g_tap.crc_errors()));
  g_last_status_ms = now_ms;
  g_loops_since_status = 0;
  g_msgs_since_status = 0;
}

}  // namespace

void setup() {
  // Drivers disabled first, before anything else can glitch.
  pinMode(PIN_DRIVERS_EN, OUTPUT);
  digitalWrite(PIN_DRIVERS_EN, DRIVERS_DISABLE_LEVEL);

  if (PIN_STATUS_LED >= 0) pinMode(PIN_STATUS_LED, OUTPUT);
  pinMode(PIN_HALL_PAN, INPUT_PULLUP);
  pinMode(PIN_HALL_TILT, INPUT_PULLUP);

  Serial.setRxBufferSize(USB_RX_BUFFER_BYTES);
  Serial.begin(USB_BAUD);
  if (POSITION_SOURCE == PositionSource::kUart2) {
    // RX only: TX pin -1 so the SiK radio's RX line is never driven.
    g_tap_serial.setRxBufferSize(USB_RX_BUFFER_BYTES);
    g_tap_serial.begin(SIK_TAP_BAUD, SERIAL_8N1, PIN_SIK_RX, -1);
  }
  Serial.printf("Antenna tracker - phase 2 (telemetry, no motors) src=%s\n",
                POSITION_SOURCE == PositionSource::kUsb ? "usb" : "uart2");
  g_mode = Mode::kUnhomed;
}

void loop() {
  const uint32_t now_ms = millis();
  poll_usb(now_ms);
  poll_tap(now_ms);
  update_led(now_ms);
  print_telemetry(now_ms);
  update_status(now_ms);
}
