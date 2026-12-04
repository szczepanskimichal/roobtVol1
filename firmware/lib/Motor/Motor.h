// Motor: one interface for every motor driver.
// The rest of the code only calls setSpeed(-100..100), so changing
// L293D -> BTS7960 later means changing one line in main.cpp.
#pragma once
#include <Arduino.h>

class Motor {
public:
  virtual ~Motor() {}
  virtual void begin() = 0;
  virtual void setSpeed(int speed) = 0;   // -100 (full reverse) .. 100 (full forward)
  void stop() { setSpeed(0); }
  void setInverted(bool inv) { _inverted = inv; }  // if a motor spins the wrong way
protected:
  bool _inverted = false;
  int prepare(int speed) {
    speed = constrain(speed, -100, 100);
    return _inverted ? -speed : speed;
  }
};

// L293D (kit chip): EN = PWM speed, IN1/IN2 = direction.
class L293DMotor : public Motor {
public:
  L293DMotor(uint8_t pwm, uint8_t in1, uint8_t in2, uint32_t freq = 1000)
    : _pwm(pwm), _in1(in1), _in2(in2), _freq(freq) {}
  void begin() override;
  void setSpeed(int speed) override;
private:
  uint8_t _pwm, _in1, _in2;
  uint32_t _freq;
};

// BTS7960 (43 A module): RPWM = forward PWM, LPWM = reverse PWM.
// Tie R_EN and L_EN to 3.3 V (or give them a pin and set it HIGH).
class BTS7960Motor : public Motor {
public:
  BTS7960Motor(uint8_t rpwm, uint8_t lpwm, uint32_t freq = 20000)
    : _rpwm(rpwm), _lpwm(lpwm), _freq(freq) {}
  void begin() override;
  void setSpeed(int speed) override;
private:
  uint8_t _rpwm, _lpwm;
  uint32_t _freq;
};
