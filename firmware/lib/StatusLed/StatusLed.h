// StatusLed: onboard WS2812 RGB LED shows rover state.
#pragma once
#include <Arduino.h>

class StatusLed {
public:
  explicit StatusLed(uint8_t pin) : _pin(pin) {}
  void set(uint8_t r, uint8_t g, uint8_t b);
  // red = no link, dim white = idle, green = forward/turn, blue = reverse
  void showDrive(bool linkOk, int left, int right);
private:
  uint8_t _pin;
  uint32_t _last = 0xFFFFFFFF;      // last color, to avoid useless writes
};
