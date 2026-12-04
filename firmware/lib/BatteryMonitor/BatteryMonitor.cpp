#include "BatteryMonitor.h"

void BatteryMonitor::begin() {
  analogSetPinAttenuation(_pin, ADC_11db);   // ADC range up to ~3.1 V
}

void BatteryMonitor::update() {
  if (millis() - _lastMs < 100) return;
  _lastMs = millis();

  float v = analogReadMilliVolts(_pin) / 1000.0f * _ratio;
  _volts = _first ? v : _volts * 0.8f + v * 0.2f;   // smooth out noise
  _first = false;

  if (!connected()) { _low = false; return; }
  if (!_low && _volts < _lowVolts) {
    _low = true;
    Serial.printf("BATTERY LOW: %.1f V, motors STOP\n", _volts);
  } else if (_low && _volts > _lowVolts + 0.5f) {
    _low = false;
    Serial.printf("BATTERY OK again: %.1f V\n", _volts);
  }
}
