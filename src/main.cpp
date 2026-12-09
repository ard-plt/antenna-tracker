// Antenna tracker firmware - Phase 3: pan/tilt axes, homing, goto/track.
// Non-blocking loop, LED heartbeat, 1 Hz status, 2 Hz az/el line, console.
// Motors stay disabled (EN high) until `home` or `zero`; any fault disables them.
// The tracker only listens: nothing here ever sends MAVLink.
#include <Arduino.h>
#include <FastAccelStepper.h>

#include "config.h"
#include "ctl_params.h"
#include "fas_stepper.h"
#include "pins.h"
#include "stream_split.h"
#include "tracker_ctl.h"
#include "tracker_math.h"
#include "tracker_state.h"

namespace {

struct SerialSink : trk::LineSink {
  void line(const char* text) override { Serial.println(text); }
};

uint32_t g_last_status_ms = 0;
uint32_t g_last_telem_ms = 0;
uint32_t g_last_aim_ms = 0;
uint32_t g_loops_since_status = 0;
uint32_t g_msgs_since_status = 0;

trk::StreamSplitter g_usb;    // UART0: console text (+ MAVLink in USB mode)
trk::StreamSplitter g_tap;    // UART2: SiK tap (UART2 mode only)
trk::TrackerState g_tracker(make_tracker_params());
trk::TrackOutput g_track{};
trk::Aim g_aim{false, 0.0, 0.0};

FastAccelStepperEngine g_engine;
FasStepper g_pan_motor, g_tilt_motor;
SerialSink g_sink;
trk::TrackerCtl g_ctl(g_pan_motor, g_tilt_motor, make_ctl_params(), g_sink);
bool g_drivers_on = false;

// HALL_SIM build: virtual magnets, the motor position stands in for the head.
const trk::SimHall g_sim_pan_hall = sim_pan_hall();
const trk::SimHall g_sim_tilt_hall = sim_tilt_hall();
double g_sim_pan_slip_deg = 0.0;
double g_sim_tilt_slip_deg = 0.0;

#if !defined(BOARD_ESP32S3)
HardwareSerial& g_tap_serial = Serial2;
#else
HardwareSerial& g_tap_serial = Serial1;
#endif

bool hall_pan() {
  if (HALL_SIMULATED) {
    return g_sim_pan_hall.active(g_pan_motor.position() / STEPS_PER_DEG + SIM_PAN_START_DEG +
                                 g_sim_pan_slip_deg);
  }
  return digitalRead(PIN_HALL_PAN) == LOW;  // active low
}

bool hall_tilt() {
  if (HALL_SIMULATED) {
    return g_sim_tilt_hall.active(g_tilt_motor.position() / STEPS_PER_DEG + SIM_TILT_START_DEG +
                                  g_sim_tilt_slip_deg);
  }
  return digitalRead(PIN_HALL_TILT) == LOW;
}

void handle_set(const trk::Command& c) {
  // Only the simulator knobs for now; config keys come with NVS in Phase 5.
  if (HALL_SIMULATED && strcmp(c.key, "slip_pan") == 0) {
    g_sim_pan_slip_deg += c.args[0];
    Serial.printf("OK sim pan slips %.1f deg\n", c.args[0]);
  } else if (HALL_SIMULATED && strcmp(c.key, "slip_tilt") == 0) {
    g_sim_tilt_slip_deg += c.args[0];
    Serial.printf("OK sim tilt slips %.1f deg\n", c.args[0]);
  } else {
    Serial.println("ERR set: unknown key");
  }
}

void handle_command(const trk::Command& c, uint32_t now_ms) {
  if (g_ctl.command(c, now_ms, hall_pan(), hall_tilt())) return;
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
    case trk::CmdType::kSet:
      handle_set(c);
      return;
    default:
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
        handle_command(trk::parse_command(g_usb.line()), now_ms);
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

void update_motion(uint32_t now_ms) {
  if (now_ms - g_last_aim_ms >= AIM_PERIOD_MS) {
    g_last_aim_ms = now_ms;
    g_track = g_tracker.update(now_ms);
    g_aim = aim_from(g_track);
  }
  g_pan_motor.service();
  g_tilt_motor.service();
  g_ctl.update(now_ms, hall_pan(), hall_tilt(), g_aim);
  if (g_ctl.drivers_enabled() != g_drivers_on) {
    g_drivers_on = g_ctl.drivers_enabled();
    digitalWrite(PIN_DRIVERS_EN, g_drivers_on ? DRIVERS_ENABLE_LEVEL : DRIVERS_DISABLE_LEVEL);
  }
}

void update_led(uint32_t now_ms) {
  if (PIN_STATUS_LED < 0) return;
  // Short blink once per period; FAULT = fast blink.
  const bool fault = g_ctl.mode() == trk::Mode::kFault;
  const uint32_t period = fault ? 200 : LED_HEARTBEAT_PERIOD_MS;
  const uint32_t on_ms = fault ? 100 : LED_HEARTBEAT_ON_MS;
  digitalWrite(PIN_STATUS_LED, (now_ms % period) < on_ms ? HIGH : LOW);
}

void print_telemetry(uint32_t now_ms) {
  if (now_ms - g_last_telem_ms < TELEM_PRINT_PERIOD_MS) return;
  g_last_telem_ms = now_ms;
  const trk::TrackOutput& o = g_track;
  if (!o.have_fix || o.origin == trk::OriginSource::kNone) {
    Serial.printf("TRK wait fix=%d src=%s sys=%u\n", o.have_fix ? 1 : 0,
                  trk::origin_source_name(o.origin), g_tracker.vehicle_sysid());
    return;
  }
  char head[64] = "";
  if (g_ctl.homed()) {
    snprintf(head, sizeof(head), " pan=%.1f head_az=%.1f head_el=%.1f", g_ctl.pan_deg(),
             trk::az_for_print(g_ctl.head_az_deg(), 0.1), g_ctl.tilt_deg());
  }
  Serial.printf("TRK az=%.1f el=%.1f d=%.0f age=%lu src=%s st=%s%s\n",
                trk::az_for_print(o.pointing.az_deg, 0.1), o.pointing.el_deg, o.pointing.slant_m,
                static_cast<unsigned long>(o.age_ms), trk::origin_source_name(o.origin),
                track_state_name(o), head);
}

void update_status(uint32_t now_ms) {
  ++g_loops_since_status;
  if (g_last_status_ms != 0 && now_ms - g_last_status_ms < STATUS_PERIOD_MS) return;
  const uint32_t dt = g_last_status_ms == 0 ? 0 : now_ms - g_last_status_ms;
  const uint32_t loop_hz = dt ? g_loops_since_status * 1000u / dt : 0;
  const uint32_t msg_hz = dt ? g_msgs_since_status * 1000u / dt : 0;
  const bool hb_ok = g_tracker.have_heartbeat() && now_ms - g_tracker.last_heartbeat_ms() < 3000;
  // Keep it short: the laptop side shares this port with MAVLink.
  Serial.printf(
      "ST mode=%s up_s=%lu loop_hz=%lu msg_hz=%lu hb=%d arm=%d crc_err=%lu en=%d pan=%.1f "
      "tilt=%.1f north=%.1f hall=%d%d%s\n",
      trk::mode_name(g_ctl.mode()), static_cast<unsigned long>(now_ms / 1000),
      static_cast<unsigned long>(loop_hz), static_cast<unsigned long>(msg_hz), hb_ok ? 1 : 0,
      g_tracker.armed() ? 1 : 0, static_cast<unsigned long>(g_usb.crc_errors() + g_tap.crc_errors()),
      g_drivers_on ? 1 : 0, g_ctl.pan_deg(), g_ctl.tilt_deg(), g_ctl.north_deg(), hall_pan() ? 1 : 0,
      hall_tilt() ? 1 : 0, HALL_SIMULATED ? " SIM" : "");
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

  g_engine.init();
  const bool steppers_ok = g_pan_motor.attach(g_engine, PIN_PAN_STEP, PIN_PAN_DIR) &&
                           g_tilt_motor.attach(g_engine, PIN_TILT_STEP, PIN_TILT_DIR);

  Serial.printf("Antenna tracker - phase 3 (axes) src=%s hall=%s\n",
                POSITION_SOURCE == PositionSource::kUsb ? "usb" : "uart2",
                HALL_SIMULATED ? "SIMULATED" : "pins");
  if (!steppers_ok) {
    g_ctl.fault("stepper init failed");
  } else {
    Serial.println("UNHOMED: send `home` (hall homing) or `zero` (head at the mark)");
  }
}

void loop() {
  const uint32_t now_ms = millis();
  poll_usb(now_ms);
  poll_tap(now_ms);
  update_motion(now_ms);
  update_led(now_ms);
  print_telemetry(now_ms);
  update_status(now_ms);
}
