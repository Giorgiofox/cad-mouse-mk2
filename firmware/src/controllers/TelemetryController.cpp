#include "controllers/TelemetryController.h"
#include <Arduino.h>
#include "Config.h"
#include "Controllers.h"

namespace {
const int kPrintEvery = 5;
}

void TelemetryController::begin() { tick_ = 0; }

bool TelemetryController::enabled() const { return Config::ENABLE_TELEMETRY; }

void TelemetryController::publish(const float motion[6], int buttonBits,
                                  bool hidReportSent) {
  if (!enabled()) {
    return;
  }

  tick_++;
  loops_++;
  const unsigned long nowMs = millis();
  if (nowMs - rateStartMs_ >= 1000) {
    hz_ = loops_ * 1000.0 / (nowMs - rateStartMs_);
    loops_ = 0;
    rateStartMs_ = nowMs;
  }
  if ((tick_ % kPrintEvery) != 0) {
    return;
  }

  Serial.print(">X:");
  Serial.println(motion[0]);
  Serial.print(">Y:");
  Serial.println(motion[1]);
  Serial.print(">Z:");
  Serial.println(motion[2]);
  Serial.print(">Rx:");
  Serial.println(motion[3]);
  Serial.print(">Ry:");
  Serial.println(motion[4]);
  Serial.print(">Rz:");
  Serial.println(motion[5]);
  Serial.print(">btn:");
  Serial.println(buttonBits & 0x0003);
  const float* r = motionController.rawAxes();
  const char* names[6] = {">rtx:", ">rty:", ">rtz:", ">rrx:", ">rry:", ">rrz:"};
  for (int i = 0; i < 6; i++) {
    Serial.print(names[i]);
    Serial.println(r[i], 3);
  }
  Serial.print(">hz:");
  Serial.println(hz_, 0);
  Serial.print(">tread:");
  Serial.println(sensorController.lastReadUs());
  Serial.print(">bmax:");
  Serial.println(sensorController.lastMaxAbs(), 1);
  Serial.print(">sens:");
  Serial.println((sensorController.sensitivityOk(0) ? 1 : 0) + (sensorController.sensitivityOk(1) ? 2 : 0) +
                 (sensorController.sensitivityOk(2) ? 4 : 0));
  Serial.print(">still:");
  Serial.println(motionController.isStill() ? 1 : 0);
  Serial.print(">hid:");
  Serial.println(hidReportSent ? 1 : 0);
}
