#include "UartDriveLink.h"

void UartDriveLink::begin(int rxPin, uint32_t baud) {
  _port.begin(baud, SERIAL_8N1, rxPin, -1);   // RX only
}

void UartDriveLink::handleLine() {
  int l, r;
  if (sscanf(_buf, "D,%d,%d", &l, &r) != 2) return;   // ignore broken lines
  l = constrain(l, -100, 100);
  r = constrain(r, -100, 100);
  if (l != _left || r != _right) Serial.printf("PAD DRIVE L=%4d R=%4d\n", l, r);
  _left = l;
  _right = r;
  _lastMs = millis();
  if (!_linkOk) {
    _linkOk = true;
    Serial.println("PAD: link OK");
  }
}

void UartDriveLink::update() {
  while (_port.available()) {
    char c = _port.read();
    if (c == '\n') {
      _buf[_len] = 0;
      handleLine();
      _len = 0;
    } else if (c != '\r' && _len < sizeof(_buf) - 1) {
      _buf[_len++] = c;
    } else if (_len >= sizeof(_buf) - 1) {
      _len = 0;                     // line too long: drop it
    }
  }
  if (_linkOk && millis() - _lastMs > _failsafeMs) {
    _linkOk = false;
    _left = _right = 0;
    Serial.println("PAD: link lost");
  }
}
