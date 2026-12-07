#include "states/CalibratingState.h"

#include <Arduino.h>

#include "Config.h"
#include "Controllers.h"
#include "StateMachine.h"

void CalibratingState::enter() {
  sensorController.beginCalibration();
  motionController.reset();
  ledController.startSpinner(Config::LED_CALIBRATING_COLOR);
}

void CalibratingState::update() {
  inputController.update();
  ledController.updateSpinner();
  sensorController.updateCalibration();

  // Keep telling the host the knob is at rest while the baseline is measured.
  const float zero[6] = {};
  hidController.sendReports(zero, inputController.buttonBits());

  if (sensorController.calibrationDone()) {
    StateMachine::idleState.flashOnNextEnter();
    stateMachine.changeState(&StateMachine::idleState);
  }
}

void CalibratingState::exit() {}
