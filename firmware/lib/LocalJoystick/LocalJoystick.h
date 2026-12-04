// LocalJoystick: the analog joystick module from the kit (2 potentiometers).
// Reads X/Y, calibrates the center at start, applies tank mixing like the
// phone page and gives left()/right() wheel speeds -100..100.
#pragma once
#include <Arduino.h>

class LocalJoystick {
public:
  LocalJoystick(uint8_t pinX, uint8_t pinY, bool invertX = false, bool invertY = false,
                int deadzone = 8)
    : _pinX(pinX), _pinY(pinY), _invX(invertX), _invY(invertY), _deadzone(deadzone) {}
  void begin();                     // keep the stick centered during start!
  void update();
  int left() const  { return _left; }
  int right() const { return _right; }
  bool moved() const { return _left != 0 || _right != 0; }
private:
  uint8_t _pinX, _pinY;
  bool _invX, _invY;
  int _deadzone;
  int _centerX = 2048, _centerY = 2048;
  int _left = 0, _right = 0;
  int axis(int raw, int center, bool invert);
};

// Tank mixing shared by every input: x = turn, y = forward, both -100..100.
void tankMix(int x, int y, int &left, int &right);
