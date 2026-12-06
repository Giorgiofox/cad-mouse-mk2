#pragma once

#include <Adafruit_NeoPixel.h>
#include <Arduino.h>

class LEDController {
 public:
  LEDController();
  void begin();
  void setSolid(unsigned long color);
  void startSpinner(unsigned long color);
  void updateSpinner();
  // Spinning rainbow (each LED a different colour), then solid finalColor.
  // Non-blocking: call updateFlash().
  void startFlash(unsigned long finalColor);
  void updateFlash();
  void off();
  // While the ring is solid, paint the half of a held button in its colour.
  // Writes to the LEDs only when the button state changes.
  void showButtons(bool left, bool right);

 private:
  enum class Mode {
    Off,
    Solid,
    Spinner,
    Flash,
  };

  void setPower(bool enabled);
  void showRainbow(unsigned long elapsedMs);
  void fillAll(unsigned long color);
  unsigned long toNeoColor(unsigned long color);

  bool isPowered_ = false;
  Mode mode_ = Mode::Off;
  unsigned long color_ = 0;
  int spinnerIndex_ = 0;
  unsigned long lastSpinnerStepMs_ = 0;
  unsigned long flashStartMs_ = 0;
  unsigned long flashStepStartMs_ = 0;
  unsigned long flashFinalColor_ = 0;
  uint8_t buttonsShown_ = 0;
  Adafruit_NeoPixel ring_;
};
