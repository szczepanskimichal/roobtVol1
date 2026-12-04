#include "StatusLed.h"

void StatusLed::set(uint8_t r, uint8_t g, uint8_t b) {
  uint32_t c = ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
  if (c == _last) return;
  _last = c;
  rgbLedWrite(_pin, r, g, b);       // Arduino core 3.x+ built-in WS2812 driver
}

void StatusLed::showDrive(bool linkOk, int left, int right) {
  if (!linkOk) { set(40, 0, 0); return; }
  int speed = max(abs(left), abs(right));
  if (speed == 0) { set(6, 6, 6); return; }
  uint8_t level = map(speed, 0, 100, 10, 255);
  if (left <= 0 && right <= 0) set(0, 0, level);
  else                         set(0, level, 0);
}
