#pragma once

#include <Arduino.h>
#include <Wire.h>
#include "TLx493D_inc.hpp"

class SensorController {
 public:
  SensorController();

  void begin();
  void readRaw(float out[9]);

  void beginCalibration();
  void updateCalibration();
  bool calibrationDone() const;

  const float* baseline() const;
  // Whether the short (x2) range was accepted by each sensor.
  bool sensitivityOk(int i) const { return sensOk_[i] && fastOk_[i]; }
  // Largest |field| component (mT) in the last reading.
  float lastMaxAbs() const { return lastMaxAbs_; }
  unsigned long lastReadUs() const { return lastReadUs_; }

 private:
  static void powerOff(int pin);
  static void powerOn(int pin);

  ifx::tlx493d::TLx493D_A2B6 mag1Sensor_;
  ifx::tlx493d::TLx493D_A2B6 mag2Sensor_;
  ifx::tlx493d::TLx493D_A2B6 mag3Sensor_;

  bool calibrationActive_ = false;
  bool calibrationDone_ = false;
  int calibrationSamples_ = 0;
  unsigned long lastCalibrationSampleMs_ = 0;
  float calibrationSum_[9] = {};
  float baseline_[9] = {};
  bool sensOk_[3] = {};
  bool fastOk_[3] = {};
  float lastMaxAbs_ = 0.0;
  unsigned long lastReadUs_ = 0;
};
