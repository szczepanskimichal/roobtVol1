// BatteryMonitor: measures battery voltage through a resistor divider.
//   battery + --[ R_top ]--+--[ R_bottom ]-- GND
//                          |
//                       ADC pin
// ratio = (R_top + R_bottom) / R_bottom, e.g. 10k + 1k -> 11.0
// low() becomes true below lowVolts and clears only above lowVolts + 0.5 V.
#pragma once
#include <Arduino.h>

class BatteryMonitor {
public:
  BatteryMonitor(uint8_t pin, float ratio, float lowVolts)
    : _pin(pin), _ratio(ratio), _lowVolts(lowVolts) {}
  void begin();
  void update();                    // call often; reads every 100 ms
  float volts() const { return _volts; }
  bool connected() const { return _volts > 3.0f; }  // below 3 V = no battery (USB only)
  bool low() const { return _low; }
private:
  uint8_t _pin;
  float _ratio, _lowVolts;
  float _volts = 0;
  bool _low = false;
  bool _first = true;
  uint32_t _lastMs = 0;
};
