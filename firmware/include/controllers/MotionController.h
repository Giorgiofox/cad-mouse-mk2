#pragma once

class MotionController {
 public:
  void reset();
  void compute(const float raw[9], const float* baseline, float dt, float out[6]);
  bool hasMotionActivity() const;
  bool isStill() const { return still_; }
  // Axes before decoupling, sign and gain (tx, ty, tz, rx, ry, rz).
  const float* rawAxes() const { return rawAxes_; }

 private:
  static float clampf(float v, float lo, float hi);
  static float hardZero(float v, float thr);
  static float lowpass(float prev, float x, float dt, float tau);
  static float axisBaseDead(int i);
  float filt_[6] = {};
  float rawAxes_[6] = {};
  float bias_[6] = {};
  bool motionActive_ = false;
  float stillMean_[6] = {};
  float stillVar_[6] = {};
  unsigned long stillSinceMs_ = 0;
  bool still_ = false;
};
