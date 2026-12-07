#pragma once

class TelemetryController {
 public:
  void begin();
  void publish(const float motion[6], int buttonBits, bool hidReportSent);
  bool enabled() const;

 private:
  int tick_ = 0;
  unsigned long loops_ = 0;
  unsigned long rateStartMs_ = 0;
  float hz_ = 0.0;
};
