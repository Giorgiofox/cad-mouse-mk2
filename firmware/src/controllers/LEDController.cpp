#include "controllers/LEDController.h"
#include "Config.h"

LEDController::LEDController()
    : ring_(Config::LED_COUNT, Config::PIN_LED_DATA,
            NEO_GRB + NEO_KHZ800) {}

void LEDController::fillAll(unsigned long color) {
  for (int i = 0; i < ring_.numPixels(); i++) {
    ring_.setPixelColor(i, color);
  }
}

unsigned long LEDController::toNeoColor(unsigned long color) {
  int r = (color >> 16) & 0xFF;
  int g = (color >> 8) & 0xFF;
  int b = color & 0xFF;
  return ring_.Color(r, g, b);
}

void LEDController::begin() {
  pinMode(Config::PIN_LED_LS, OUTPUT);
  digitalWrite(Config::PIN_LED_LS, LOW);

  ring_.begin();
  ring_.setBrightness(Config::LED_BRIGHTNESS);
  ring_.show();
}

void LEDController::setPower(bool enabled) {
  if (enabled == isPowered_) {
    return;
  }

  isPowered_ = enabled;
  digitalWrite(Config::PIN_LED_LS, enabled ? HIGH : LOW);
  delay(10);
  
}

void LEDController::setSolid(unsigned long color) {
  mode_ = Mode::Solid;
  color_ = toNeoColor(color);
  buttonsShown_ = 0;
  setPower(true);
  fillAll(color_);
  ring_.show();
}

void LEDController::startSpinner(unsigned long color) {
  mode_ = Mode::Spinner;
  color_ = toNeoColor(color);
  spinnerIndex_ = 0;
  lastSpinnerStepMs_ = 0;
  setPower(true);
}

void LEDController::updateSpinner() {
  if (mode_ != Mode::Spinner) {
    return;
  }

  const unsigned long now = millis();
  if (lastSpinnerStepMs_ != 0 && (now - lastSpinnerStepMs_) < 60) {
    return;
  }
  lastSpinnerStepMs_ = now;

  fillAll(0);
  int pixelCount = ring_.numPixels();
  ring_.setPixelColor(spinnerIndex_, color_);
  ring_.show();

  spinnerIndex_++;
  if (spinnerIndex_ >= pixelCount) {
    spinnerIndex_ = 0;
  }
}

namespace {
// Calibration done: a rainbow across the ring (each LED a different hue)
// that spins two full turns, then the ring goes solid.
const unsigned long kRainbowTurnMs = 700;
const int kRainbowTurns = 2;
const unsigned long kRainbowFrameMs = 15;
}  // namespace

void LEDController::showRainbow(unsigned long elapsedMs) {
  const int n = ring_.numPixels();
  const uint16_t offset =
      (uint16_t)((elapsedMs % kRainbowTurnMs) * 65536UL / kRainbowTurnMs);
  for (int i = 0; i < n; i++) {
    const uint16_t hue = (uint16_t)(offset + (uint32_t)i * 65536UL / n);
    ring_.setPixelColor(i, ring_.gamma32(ring_.ColorHSV(hue)));
  }
  ring_.show();
}

void LEDController::startFlash(unsigned long finalColor) {
  mode_ = Mode::Flash;
  flashFinalColor_ = finalColor;
  flashStartMs_ = millis();
  flashStepStartMs_ = flashStartMs_;
  setPower(true);
  showRainbow(0);
}

void LEDController::updateFlash() {
  if (mode_ != Mode::Flash) {
    return;
  }
  const unsigned long now = millis();
  if ((now - flashStepStartMs_) < kRainbowFrameMs) {
    return;
  }
  flashStepStartMs_ = now;
  const unsigned long elapsed = now - flashStartMs_;
  if (elapsed >= kRainbowTurnMs * kRainbowTurns) {
    setSolid(flashFinalColor_);
    return;
  }
  showRainbow(elapsed);
}

void LEDController::showButtons(bool left, bool right) {
  const uint8_t state = (left ? 1 : 0) | (right ? 2 : 0);
  if (mode_ != Mode::Solid || state == buttonsShown_) {
    return;
  }
  buttonsShown_ = state;
  const unsigned long leftColor = toNeoColor(Config::LED_LEFT_BTN_COLOR);
  const unsigned long rightColor = toNeoColor(Config::LED_RIGHT_BTN_COLOR);
  for (int i = 0; i < ring_.numPixels(); i++) {
    unsigned long c = color_;
    if (left && (Config::LED_LEFT_MASK >> i) & 1) c = leftColor;
    if (right && (Config::LED_RIGHT_MASK >> i) & 1) c = rightColor;
    ring_.setPixelColor(i, c);
  }
  ring_.show();
}

void LEDController::off() {
  mode_ = Mode::Off;
  fillAll(0);
  ring_.show();
  setPower(false);
}
