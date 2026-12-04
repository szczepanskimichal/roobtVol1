// UartDriveLink: wheel speeds from another board over a wire (UART).
// Expects lines "D,<left>,<right>\n" with values -100..100, e.g. from the
// PS3 pad receiver. Same failsafe idea as DriveLink: no line for
// failsafeMs -> linkOk() false and speeds 0.
#pragma once
#include <Arduino.h>

class UartDriveLink {
public:
  UartDriveLink(HardwareSerial &port, uint32_t failsafeMs = 500)
    : _port(port), _failsafeMs(failsafeMs) {}
  void begin(int rxPin, uint32_t baud = 115200);
  void update();                    // call often in loop()
  bool linkOk() const { return _linkOk; }
  int left() const  { return _left; }
  int right() const { return _right; }
private:
  HardwareSerial &_port;
  uint32_t _failsafeMs;
  char _buf[32];
  uint8_t _len = 0;
  int _left = 0, _right = 0;
  uint32_t _lastMs = 0;
  bool _linkOk = false;
  void handleLine();
};
