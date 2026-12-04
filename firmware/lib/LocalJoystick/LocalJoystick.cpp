#include "LocalJoystick.h"

void tankMix(int x, int y, int &left, int &right) {
  left = y + x;
  right = y - x;
  int m = max(abs(left), abs(right));
  if (m > 100) { left = left * 100 / m; right = right * 100 / m; }
}

void LocalJoystick::begin() {
  long sx = 0, sy = 0;
  for (int i = 0; i < 16; i++) { sx += analogRead(_pinX); sy += analogRead(_pinY); delay(2); }
  _centerX = sx / 16;
  _centerY = sy / 16;
  Serial.printf("JOYSTICK: center X=%d Y=%d\n", _centerX, _centerY);
}

int LocalJoystick::axis(int raw, int center, bool invert) {
  int span = raw >= center ? 4095 - center : center;
  if (span < 1) span = 1;
  int v = constrain((raw - center) * 100 / span, -100, 100);
  if (invert) v = -v;
  return abs(v) < _deadzone ? 0 : v;
}

void LocalJoystick::update() {
  int x = axis(analogRead(_pinX), _centerX, _invX);
  int y = axis(analogRead(_pinY), _centerY, _invY);
  int l, r;
  tankMix(x, y, l, r);
  if (l != _left || r != _right) Serial.printf("JOY L=%4d R=%4d\n", l, r);
  _left = l;
  _right = r;
}
