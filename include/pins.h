// Pin map - the ONLY place pins are defined.
// Must match docs/HARDWARE.md ("Pin map" section). Change both together.
#pragma once

#if defined(BOARD_ESP32S3)
// ESP32-S3 fallback (docs/HARDWARE.md, "Using an ESP32-S3 instead")
constexpr int PIN_PAN_STEP   = 4;
constexpr int PIN_PAN_DIR    = 5;
constexpr int PIN_TILT_STEP  = 6;
constexpr int PIN_TILT_DIR   = 7;
constexpr int PIN_DRIVERS_EN = 15;  // shared, active low, 10k pull-up
constexpr int PIN_HALL_PAN   = 12;  // INPUT_PULLUP, active low
constexpr int PIN_HALL_TILT  = 13;
constexpr int PIN_FLT_PAN    = 10;  // DRV8825 FLT, INPUT_PULLUP, active low; read when flt_wired=1
constexpr int PIN_FLT_TILT   = 11;
constexpr int PIN_SIK_RX     = 39;  // UART1 RX, listen-only tap
constexpr int PIN_SIK_TX     = -1;  // never driven
constexpr int PIN_VBAT_ADC   = 1;
constexpr int PIN_STATUS_LED = -1;  // GUESS: HARDWARE.md names no LED pin for the S3
#else
// ESP32 DevKit V1 (default)
constexpr int PIN_PAN_STEP   = 25;
constexpr int PIN_PAN_DIR    = 26;
constexpr int PIN_TILT_STEP  = 27;
constexpr int PIN_TILT_DIR   = 14;
constexpr int PIN_DRIVERS_EN = 13;  // shared, active low, 10k pull-up -> disabled at boot
constexpr int PIN_HALL_PAN   = 32;  // INPUT_PULLUP, active low
constexpr int PIN_HALL_TILT  = 33;
constexpr int PIN_FLT_PAN    = 18;  // DRV8825 FLT, INPUT_PULLUP, active low; read when flt_wired=1
constexpr int PIN_FLT_TILT   = 19;
constexpr int PIN_SIK_RX     = 16;  // UART2 RX, listen-only tap
constexpr int PIN_SIK_TX     = 17;  // reserved, NOT connected in tap mode
constexpr int PIN_VBAT_ADC   = 34;  // ADC1, input only, divider 100k/33k
constexpr int PIN_STATUS_LED = 2;   // onboard LED (output only)
#endif

constexpr int DRIVERS_ENABLE_LEVEL  = 0;  // DRV8825 /EN is active low
constexpr int DRIVERS_DISABLE_LEVEL = 1;
