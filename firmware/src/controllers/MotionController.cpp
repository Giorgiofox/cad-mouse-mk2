#include "controllers/MotionController.h"

#include <Arduino.h>
#include <math.h>

#include "Config.h"

namespace {
enum RawIndex {
  RAW_MAG1_X = 0,
  RAW_MAG1_Y,
  RAW_MAG1_Z,
  RAW_MAG2_X,
  RAW_MAG2_Y,
  RAW_MAG2_Z,
  RAW_MAG3_X,
  RAW_MAG3_Y,
  RAW_MAG3_Z
};

enum AxisIndex {
  AXIS_TX = 0,
  AXIS_TY,
  AXIS_TZ,
  AXIS_RX,
  AXIS_RY,
  AXIS_RZ
};
}  // namespace

void MotionController::reset() {
  for (int i = 0; i < 6; i++) {
    filt_[i] = 0.0;
    bias_[i] = 0.0;
  }
  motionActive_ = false;
  for (int i = 0; i < 6; i++) {
    stillMean_[i] = 0.0;
    stillVar_[i] = 1.0;  // start "not still" until real readings come in
  }
  stillSinceMs_ = 0;
  still_ = false;
}

float MotionController::clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

float MotionController::hardZero(float v, float thr) {
  return (fabs(v) < thr) ? 0.0 : v;
}

float MotionController::lowpass(float prev, float x, float dt, float tau) {
  if (tau <= 0.0) return x;
  const float a = dt / (tau + dt);
  return prev + a * (x - prev);
}

float MotionController::axisBaseDead(int i) {
  return (i < 3) ? Config::DEAD_T : Config::DEAD_R;
}

void MotionController::compute(const float raw[9], const float* baseline, float dt,
                               float out[6]) {
  // Baseline subtraction converts magnetic deltas around the calibrated rest pose.
  const float mag1x = raw[RAW_MAG1_X] - baseline[RAW_MAG1_X];
  const float mag1y = raw[RAW_MAG1_Y] - baseline[RAW_MAG1_Y];
  const float mag1z = raw[RAW_MAG1_Z] - baseline[RAW_MAG1_Z];
  const float mag2x = raw[RAW_MAG2_X] - baseline[RAW_MAG2_X];
  const float mag2y = raw[RAW_MAG2_Y] - baseline[RAW_MAG2_Y];
  const float mag2z = raw[RAW_MAG2_Z] - baseline[RAW_MAG2_Z];
  const float mag3x = raw[RAW_MAG3_X] - baseline[RAW_MAG3_X];
  const float mag3y = raw[RAW_MAG3_Y] - baseline[RAW_MAG3_Y];
  const float mag3z = raw[RAW_MAG3_Z] - baseline[RAW_MAG3_Z];

  // Translation:
  //   Tx = (mag1x + mag2x + mag3x) / 3
  //   Ty = (mag1y + mag2y + mag3y) / 3
  //   Tz = (mag1z + mag2z + mag3z) / 3
  const float tx = (mag1x + mag2x + mag3x) / 3.0;
  const float ty = (mag1y + mag2y + mag3y) / 3.0;
  const float tz = (mag1z + mag2z + mag3z) / 3.0;

  // Physical PCB layout:
  // MAG2 = top left, MAG3 = top right, MAG1 = bottom.
  const float mag2PosX = -0.5;
  const float mag2PosY = sqrt(3.0) / 6.0;

  const float mag3PosX = 0.5;
  const float mag3PosY = sqrt(3.0) / 6.0;

  const float mag1PosX = 0.0;
  const float mag1PosY = -sqrt(3.0) / 3.0;

  // Rotation estimates:
  //   Ry = mag3z - mag2z
  //     right sensor minus left sensor
  //     -> side to side tilt across the top edge
  //
  //   Rx = sqrt(3) * (mag2z + mag3z - 2 * mag1z) / 3
  //     top pair minus bottom sensor
  //     -> front/back tilt of the triangle
  const float rx = (sqrt(3.0) * (mag2z + mag3z - 2.0 * mag1z)) / 3.0;
  const float ry = (mag3z - mag2z);

  //   Rz = sum_i (posXi * magYi - posYi * magXi)
  // Each sensor contributes according to its x/y position in the triangle.
  const float swirlNum =
      (mag2PosX * mag2y - mag2PosY * mag2x) +
      (mag3PosX * mag3y - mag3PosY * mag3x) +
      (mag1PosX * mag1y - mag1PosY * mag1x);
  const float rz = swirlNum;

  rawAxes_[0] = tx;
  rawAxes_[1] = ty;
  rawAxes_[2] = tz;
  rawAxes_[3] = rx;
  rawAxes_[4] = ry;
  rawAxes_[5] = rz;

  const int iy = (ry >= 0.0) ? 0 : 1;
  const int ix = (rx >= 0.0) ? 0 : 1;
  const float txc = tx - (Config::K_TX_RY[iy] + Config::K2_TX_RY[iy] * fabs(ry)) * ry;
  const float tyc = ty - (Config::K_TY_RX[ix] + Config::K2_TY_RX[ix] * fabs(rx)) * rx;

  // Apply sign fixes and gains
  float y[6];
  y[AXIS_TX] = Config::SIGN_AXIS[AXIS_TX] * txc * Config::GAIN_T[AXIS_TX];
  y[AXIS_TY] = Config::SIGN_AXIS[AXIS_TY] * tyc * Config::GAIN_T[AXIS_TY];
  y[AXIS_TZ] = Config::SIGN_AXIS[AXIS_TZ] * tz * Config::GAIN_T[AXIS_TZ];
  y[AXIS_RX] = Config::SIGN_AXIS[AXIS_RX] * rx * Config::GAIN_R[AXIS_RX - 3];
  y[AXIS_RY] = Config::SIGN_AXIS[AXIS_RY] * ry * Config::GAIN_R[AXIS_RY - 3];
  y[AXIS_RZ] = Config::SIGN_AXIS[AXIS_RZ] * rz * Config::GAIN_R[AXIS_RZ - 3];

  // Dominant-axis suppression of what is left of the cross-talk.
  if (Config::CROSSTALK_DOMINANCE_POW > 0.0) {
    const int pairs[2][2] = {{AXIS_TY, AXIS_RX}, {AXIS_TX, AXIS_RY}};
    for (int p = 0; p < 2; p++) {
      const float t = fabs(y[pairs[p][0]]);
      const float r = fabs(y[pairs[p][1]]);
      if (r > t && r > 0.0) {
        y[pairs[p][0]] *= powf(t / r, Config::CROSSTALK_DOMINANCE_POW);
      }
    }
  }

  // Spin cross-talk: Rz drags Tz, Rx and Ry with it (see Config.h).
  if (Config::SPIN_DOMINANCE_POW > 0.0) {
    const float spin = fabs(rz) - Config::SPIN_FREE;
    if (spin > 0.0) {
      const int axes[3] = {AXIS_TZ, AXIS_RX, AXIS_RY};
      const float raws[3] = {tz, rx, ry};
      const float ks[3] = {Config::K_TZ_RZ, Config::K_RXY_RZ, Config::K_RXY_RZ};
      for (int j = 0; j < 3; j++) {
        const float a = fabs(raws[j]);
        const float b = ks[j] * spin;
        if (b > a) y[axes[j]] *= powf(a / b, Config::SPIN_DOMINANCE_POW);
      }
    }
  }

  // Stillness: short-term jitter of every raw axis below the sensor noise.
  const unsigned long nowMs = millis();
  {
    const float a = dt / (Config::STILL_TAU_S + dt);
    bool quiet = true;
    for (int i = 0; i < 6; i++) {
      const float d = rawAxes_[i] - stillMean_[i];
      stillMean_[i] += a * d;
      stillVar_[i] += a * (d * d - stillVar_[i]);
      const float lim = (i < 3) ? Config::STILL_STD_T : Config::STILL_STD_R;
      const float cap = Config::STILL_CAP * lim;
      if (stillVar_[i] > cap * cap) stillVar_[i] = cap * cap;
      if (stillVar_[i] > lim * lim) quiet = false;
    }
    if (!quiet) {
      stillSinceMs_ = 0;
    } else if (stillSinceMs_ == 0) {
      stillSinceMs_ = nowMs;
    }
    still_ = stillSinceMs_ != 0 && (nowMs - stillSinceMs_) >= Config::STILL_MS;
  }

  // Auto-zero only while nobody touches the knob (see stillness above). The
  // earlier threshold-based auto-zero also ran while the knob was being moved
  // through the centre, cancelling part of the movement and leaving an offset.
  if (still_) {
    const float a = dt / (Config::AUTOZERO_TAU_S + dt);
    for (int i = 0; i < 6; i++) {
      bias_[i] += a * (y[i] - bias_[i]);
    }
  }
  for (int i = 0; i < 6; i++) {
    y[i] -= bias_[i];
  }

  // Filter always, then a continuous dead zone: the output starts from 0 at
  // the edge of the dead zone and reaches AXIS_LIMIT at full deflection.
  // (The original code reset the filter and cut the output to 0 below the
  // dead zone, so crossing it made the axis jump between 0 and >= dead.)
  motionActive_ = false;
  for (int i = 0; i < 6; i++) {
    const float dead = axisBaseDead(i);

    filt_[i] = lowpass(filt_[i], y[i], dt, Config::SMOOTH_TAU_S);

    const float mag = fabs(filt_[i]);
    float v = 0.0;
    if (mag > dead) {
      float u = (mag - dead) / (Config::AXIS_LIMIT - dead);
      if (u > 1.0) u = 1.0;
      const float e = Config::RESPONSE_EXPO;
      v = Config::AXIS_LIMIT * ((1.0 - e) * u + e * u * u * u);
      if (filt_[i] < 0.0) v = -v;
    }
    out[i] = clampf(v, -Config::AXIS_LIMIT, Config::AXIS_LIMIT);
    if (out[i] != 0.0) {
      motionActive_ = true;
    }
  }
}

bool MotionController::hasMotionActivity() const { return motionActive_; }
