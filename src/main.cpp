// Antenna tracker firmware. Hardware glue only: serial ports, stepper engine,
// hall pins, battery ADC, EN pin, LED. Everything else is lib/app TrackerApp,
// the same code the host harness (src/native/) runs.
// Motors stay disabled (EN high) until `home` or `zero`; any fault disables them.
// The tracker only listens: nothing here ever sends MAVLink.
#include <Arduino.h>
#include <FastAccelStepper.h>

#include "config.h"
#include "ctl_params.h"
#include "fas_stepper.h"
#include "nvs_store.h"
#include "pins.h"
#include "stream_split.h"
#include "tracker_app.h"

namespace {

struct SerialSink : trk::LineSink {
  void line(const char* text) override { Serial.println(text); }
};

trk::StreamSplitter g_usb;    // UART0: console text (+ MAVLink in USB mode)
trk::StreamSplitter g_tap;    // UART2: SiK tap (UART2 mode only)
FastAccelStepperEngine g_engine;
FasStepper g_pan_motor, g_tilt_motor;
NvsStore g_store;
SerialSink g_sink;
trk::TrackerApp g_app(g_pan_motor, g_tilt_motor, g_store, g_sink,
                      make_app_config(HALL_SIMULATED, TELEM_PRINT_PERIOD_MS), default_settings());
bool g_drivers_on = false;
double g_vbat_v = 0.0;
uint32_t g_last_vbat_ms = 0;

// Simulator build: virtual magnets, the motor position stands in for the head.
const trk::SimHall g_sim_pan_hall = sim_pan_hall();
const trk::SimHall g_sim_tilt_hall = sim_tilt_hall();

#if !defined(BOARD_ESP32S3)
HardwareSerial& g_tap_serial = Serial2;
#else
HardwareSerial& g_tap_serial = Serial1;
#endif

bool hall_pan() {
  if (HALL_SIMULATED) {
    return g_sim_pan_hall.active(g_pan_motor.position() / STEPS_PER_DEG + SIM_PAN_START_DEG +
                                 g_app.sim_slip_pan_deg);
  }
  return digitalRead(PIN_HALL_PAN) == LOW;  // active low
}

bool hall_tilt() {
  if (HALL_SIMULATED) {
    return g_sim_tilt_hall.active(g_tilt_motor.position() / STEPS_PER_DEG + SIM_TILT_START_DEG +
                                  g_app.sim_slip_tilt_deg);
  }
  return digitalRead(PIN_HALL_TILT) == LOW;
}

void poll_usb(uint32_t now_ms) {
  while (Serial.available() > 0) {
    const int ch = Serial.read();
    if (ch < 0) break;
    switch (g_usb.feed(static_cast<uint8_t>(ch))) {
      case trk::StreamSplitter::Event::kMavlink:
        if (POSITION_SOURCE == PositionSource::kUsb) g_app.on_mavlink(g_usb.message(), now_ms);
        break;
      case trk::StreamSplitter::Event::kTextLine:
        g_app.on_line(g_usb.line(), now_ms);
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
      g_app.on_mavlink(g_tap.message(), now_ms);
    }
  }
}

void read_battery(uint32_t now_ms) {
  if (now_ms - g_last_vbat_ms < VBAT_PERIOD_MS) return;
  g_last_vbat_ms = now_ms;
  // analogReadMilliVolts uses the chip's eFuse ADC calibration.
  g_vbat_v = analogReadMilliVolts(PIN_VBAT_ADC) / 1000.0 * VBAT_DIVIDER_RATIO;
}

void update_outputs(uint32_t now_ms) {
  const bool on = g_app.ctl().drivers_enabled();
  if (on != g_drivers_on) {
    g_drivers_on = on;
    digitalWrite(PIN_DRIVERS_EN, on ? DRIVERS_ENABLE_LEVEL : DRIVERS_DISABLE_LEVEL);
  }
  if (PIN_STATUS_LED < 0) return;
  // Short blink once per period; FAULT = fast blink.
  const bool fault = g_app.ctl().mode() == trk::Mode::kFault;
  const uint32_t period = fault ? 200 : LED_HEARTBEAT_PERIOD_MS;
  const uint32_t on_ms = fault ? 100 : LED_HEARTBEAT_ON_MS;
  digitalWrite(PIN_STATUS_LED, (now_ms % period) < on_ms ? HIGH : LOW);
}

}  // namespace

void setup() {
  // Drivers disabled first, before anything else can glitch.
  pinMode(PIN_DRIVERS_EN, OUTPUT);
  digitalWrite(PIN_DRIVERS_EN, DRIVERS_DISABLE_LEVEL);

  if (PIN_STATUS_LED >= 0) pinMode(PIN_STATUS_LED, OUTPUT);
  pinMode(PIN_HALL_PAN, INPUT_PULLUP);
  pinMode(PIN_HALL_TILT, INPUT_PULLUP);
  pinMode(PIN_FLT_PAN, INPUT_PULLUP);   // FLT is open drain: low = fault, high = ok or not wired
  pinMode(PIN_FLT_TILT, INPUT_PULLUP);
  analogSetPinAttenuation(PIN_VBAT_ADC, ADC_11db);  // full 0-3.1 V range

  Serial.setRxBufferSize(USB_RX_BUFFER_BYTES);
  Serial.begin(USB_BAUD);
  if (POSITION_SOURCE == PositionSource::kUart2) {
    // RX only: TX pin -1 so the SiK radio's RX line is never driven.
    g_tap_serial.setRxBufferSize(USB_RX_BUFFER_BYTES);
    g_tap_serial.begin(SIK_TAP_BAUD, SERIAL_8N1, PIN_SIK_RX, -1);
  }

  g_engine.init();
  const bool steppers_ok = g_pan_motor.attach(g_engine, PIN_PAN_STEP, PIN_PAN_DIR, DIR_CHANGE_DELAY_US) &&
                           g_tilt_motor.attach(g_engine, PIN_TILT_STEP, PIN_TILT_DIR, DIR_CHANGE_DELAY_US);
  const bool nvs_ok = g_store.begin();

  Serial.printf("Antenna tracker src=%s hall=%s\n",
                POSITION_SOURCE == PositionSource::kUsb ? "usb" : "uart2",
                HALL_SIMULATED ? "SIMULATED (no motors/sensors needed)" : "pins");
  g_app.begin(millis());
  if (!nvs_ok) Serial.println("WARN settings flash unavailable: `save` will fail");
  if (!steppers_ok) {
    g_app.fault("stepper init failed");
  } else {
    Serial.println("UNHOMED: send `home` (hall homing) or `zero` (head at the mark)");
  }
}

void loop() {
  const uint32_t now_ms = millis();
  poll_usb(now_ms);
  poll_tap(now_ms);
  read_battery(now_ms);
  g_pan_motor.service();
  g_tilt_motor.service();
  g_app.set_crc_errors(g_usb.crc_errors() + g_tap.crc_errors());
  g_app.set_driver_flt(digitalRead(PIN_FLT_PAN) == LOW, digitalRead(PIN_FLT_TILT) == LOW);
  g_app.update(now_ms, hall_pan(), hall_tilt(), g_vbat_v);
  update_outputs(now_ms);
}
