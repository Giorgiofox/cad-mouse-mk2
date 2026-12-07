#include "states/IdleState.h"

#include <Arduino.h>

#include "Config.h"
#include "Controllers.h"
#include "StateMachine.h"

void IdleState::enter() {
  lastUpdateUs_ = 0;
  lastActivityMs_ = millis();
  if (flashOnEnter_) {
    flashOnEnter_ = false;
    ledController.startFlash(Config::LED_IDLE_COLOR);
  } else {
    ledController.setSolid(Config::LED_IDLE_COLOR);
  }
}

bool IdleState::handleCalibrationRequest() {
  if (inputController.takeCalibrationRequest()) {
    stateMachine.changeState(&StateMachine::calibratingState);
    return true;
  }
  return false;
}

void IdleState::runMotionPipeline(float dt, unsigned long now) {
  float raw[9] = {};
  sensorController.readRaw(raw);

  float motion[6] = {};
  motionController.compute(raw, sensorController.baseline(), dt, motion);

  if (motionController.hasMotionActivity()) {
    lastActivityMs_ = now;
  }

  const uint16_t buttonBits = inputController.buttonBits();
  const bool hidReportSent = hidController.sendReports(motion, buttonBits);
  if (telemetryController.enabled()) {
    telemetryController.publish(motion, buttonBits, hidReportSent);
  }
}

void IdleState::handleSleepTransition(unsigned long now) {
  const unsigned long inactiveMs = now - lastActivityMs_;
  if (inactiveMs >= Config::IDLE_SLEEP_TIMEOUT_MS) {
    stateMachine.changeState(&StateMachine::sleepState);
  }
}

void IdleState::update() {
  inputController.update();
  ledController.updateFlash();
  {
    const uint16_t bits = inputController.buttonBits();
    ledController.showButtons(bits & 0x0001, bits & 0x0002);
  }

  if (handleCalibrationRequest()) {
    return;
  }

  const unsigned long now = millis();
  if (inputController.takeActivity()) {
    lastActivityMs_ = now;
  }

  // The loop now runs at ~750 Hz, so time steps are measured in microseconds.
  const unsigned long nowUs = micros();
  const float dt = (lastUpdateUs_ == 0) ? 0.001
                                        : ((nowUs - lastUpdateUs_) / 1000000.0);
  lastUpdateUs_ = nowUs == 0 ? 1 : nowUs;
  runMotionPipeline(dt, now);
  handleSleepTransition(now);
}

void IdleState::exit() {}
