#pragma once

#include <Arduino.h>

namespace Config {

const bool ENABLE_TELEMETRY = true;

// Hardware pins (XIAO RP2040)
const int PIN_RIGHT_BTN = D0;
const int PIN_LEFT_BTN = D2;
const int PIN_LED_DATA = D3;
const int PIN_LED_LS = D1;
const int PIN_MAG1_LS = D10;
const int PIN_MAG2_LS = D9;
const int PIN_MAG3_LS = D8;

// Samples for calibration offset
const int ZERO_SAMPLES = 200;

// Gains and sign fixes
const float GAIN_T[3] = {50.0, 50.0, 36.0};  // pan L/R, zoom, pan up/down (was 28, 28, 24)
const float GAIN_R[3] = {8.0, 8.0, 20.0};  // tilt, roll, spin (was 18, 18, 20)
const int SIGN_AXIS[6] = {-1, +1, -1, +1, +1, +1};

// Cross-talk removal, in raw units before gain: tilting the knob also slides
// the magnets sideways, which reads as a translation.
//   ty -= K_TY_RX * rx   (tilt forward/back -> fake zoom)
//   tx -= K_TX_RY * ry   (roll left/right  -> fake pan L/R)
// One coefficient for each direction (index 0: rx/ry > 0, 1: < 0).
// Measured from recordings of pure tilt and pure roll.
const float K_TY_RX[2] = {-0.271, -0.471};
const float K_TX_RY[2] = {-0.304, -0.379};

// Dominant-axis suppression, after gains: while the tilt output is larger
// than the zoom output, zoom is scaled by (zoom/tilt)^POW; same for roll and
// pan L/R. 0 disables it.
const float CROSSTALK_DOMINANCE_POW = 2.0;
// Spin (Rz) past about half travel also pulls the knob along Z (pan up/down)
// and tilts it a little, in both directions (measured: raw tz up to ~1.5 * |rz|).
// Those axes are scaled by (|a| / (K * (|rz| - SPIN_FREE)))^SPIN_DOMINANCE_POW
// when that ratio is below 1. Pure tilts and pushes keep |rz| < 5.5.
const float SPIN_FREE = 5.0;
const float K_TZ_RZ = 5.0;
const float K_RXY_RZ = 3.0;
const float SPIN_DOMINANCE_POW = 3.0;

// Dead zones
const float DEAD_T = 6.0;   // was 16
const float DEAD_R = 6.0;   // was 20

// Response curve past the dead zone, u = 0..1 of the travel:
//   out = AXIS_LIMIT * ((1 - RESPONSE_EXPO) * u + RESPONSE_EXPO * u^3)
// 0 = linear; higher starts gentler and speeds up toward the end.
const float RESPONSE_EXPO = 0.15;

// Auto-zero: while every axis stays within AUTOZERO_THR of its rest value,
// the rest value follows slowly (time constant AUTOZERO_TAU_S), removing the
// offset left by the spring when the knob does not return exactly to centre.
const float AUTOZERO_THR = 60.0;  // was 30: spin leaves Rz ~40-50 off after release
const float AUTOZERO_TAU_S = 1.5;

// Smoothing
const float SMOOTH_TAU_S = 0.08;

// Final axis output range
const float AXIS_LIMIT = 350.0;

// RGB LEDs
const int LED_COUNT = 8;
const int LED_BRIGHTNESS = 40;
const unsigned long LED_IDLE_COLOR = 0x00FF00;
const unsigned long LED_CALIBRATING_COLOR = 0x0000FF;
// Button feedback: while a button is held, its half of the ring changes colour.
// Bit i = LED i (chain order D1..D8). D1-D4 sit on the board's -X half.
// If the halves come out swapped, exchange the two masks.
const uint8_t LED_LEFT_MASK = 0x0F;
const uint8_t LED_RIGHT_MASK = 0xF0;
const unsigned long LED_LEFT_BTN_COLOR = 0xFF0000;
const unsigned long LED_RIGHT_BTN_COLOR = 0x0000FF;

// FSM timing
const long IDLE_SLEEP_TIMEOUT_MS = 2 * 60 * 1000;

}  // namespace Config
