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
const float GAIN_T[3] = {75.0, 75.0, 50.0};  // pan L/R, zoom, pan up/down (was 28, 28, 24, then 50, 50, 36)
const float GAIN_R[3] = {8.0, 8.0, 20.0};  // tilt, roll, spin (was 18, 18, 20)
const int SIGN_AXIS[6] = {-1, +1, -1, +1, +1, +1};

// Cross-talk removal, in raw units before gain: tilting the knob also slides
// the magnets sideways, which reads as a translation. The slide grows faster
// than the tilt near the end of travel, so the coefficient grows with it:
//   k(r) = K1 + K2 * |r|
//   ty -= k(rx) * rx   (tilt forward/back -> fake zoom)
//   tx -= k(ry) * ry   (roll left/right  -> fake pan L/R)
// One pair for each direction (index 0: rx/ry > 0, 1: < 0).
// Fitted on recordings of pure tilts and rolls with the 0.6 mm spring and a
// weighted base (residual about 0.45 raw units rms).
const float K_TY_RX[2] = {-0.1785, -0.1253};
const float K2_TY_RX[2] = {-0.00278, -0.00667};
const float K_TX_RY[2] = {-0.2300, -0.2908};
const float K2_TX_RY[2] = {-0.00246, -0.00303};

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
const float DEAD_T = 3.5;   // was 16, then 6, 3, 2
const float DEAD_R = 3.5;   // was 20, then 6, 3, 2

// Response curve past the dead zone, u = 0..1 of the travel:
//   out = AXIS_LIMIT * ((1 - RESPONSE_EXPO) * u + RESPONSE_EXPO * u^3)
// 0 = linear; higher starts gentler and speeds up toward the end; negative
// (down to -0.5) starts steeper, for more response to small movements, and
// flattens toward the end.
const float RESPONSE_EXPO = -0.4;  // was 0.15

// Auto-zero: once the knob is free (see stillness below), whatever it reads
// becomes the new zero, with this time constant.
// (Before: a threshold-based auto-zero, AUTOZERO_THR 60 with a fast window after
// release; it also fired while the knob passed through the centre during a
// movement, cancelling part of it and then drifting.)
const float AUTOZERO_TAU_S = 0.15;  // was 0.25

// Smoothing
const float SMOOTH_TAU_S = 0.05;  // was 0.08 (with ~130 readings/s; now ~750)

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

// Re-zero on stillness: nobody's hand is perfectly still, so when every raw
// axis keeps its short-term jitter (std over ~STILL_TAU_S) below the sensor
// noise level for STILL_MS, the knob is free and whatever it reads is taken as
// the new zero, however large. This covers any offset, for example after
// the spring returns slowly to centre, the mouse is moved or the field
// around it changes.
// Measured at rest: std ~0.035 (translations), ~0.08 (rotations); a hand
// holding the knob as still as possible: >= 0.10 and >= 0.25.
const float STILL_TAU_S = 0.2;  // was 0.3
const float STILL_STD_T = 0.05;  // was 0.06
const float STILL_STD_R = 0.12;  // was 0.18
const unsigned long STILL_MS = 400;  // was 1500
// The jitter estimate is capped at STILL_CAP times its limit, so after a fast
// movement it drops back within ~1 s instead of ~3 s.
const float STILL_CAP = 8.0;

// USB reports: besides every change, the axes report is repeated every
// HID_REPEAT_MOVING_MS while the knob is deflected and every HID_REPEAT_IDLE_MS
// at rest, so the host recovers from a lost report.
const unsigned long HID_REPEAT_MOVING_MS = 8;
const unsigned long HID_REPEAT_IDLE_MS = 100;

// FSM timing
const long IDLE_SLEEP_TIMEOUT_MS = 10 * 60 * 1000;  // was 2 min

}  // namespace Config
