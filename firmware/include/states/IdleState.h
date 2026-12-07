#pragma once

#include "State.h"

class IdleState : public State {
 public:
  void enter() override;
  void update() override;
  void exit() override;
  // Next enter() plays the calibration-done flash before going solid.
  void flashOnNextEnter() { flashOnEnter_ = true; }

 private:
  bool handleCalibrationRequest();
  void runMotionPipeline(float dt, unsigned long now);
  void handleSleepTransition(unsigned long now);

  unsigned long lastUpdateUs_ = 0;
  unsigned long lastActivityMs_ = 0;
  bool flashOnEnter_ = false;
};
