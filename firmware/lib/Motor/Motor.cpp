#include "Motor.h"

static const uint8_t PWM_BITS = 10;           // duty 0..1023
static const uint32_t PWM_MAX = (1u << PWM_BITS) - 1;

static uint32_t toDuty(int speed) {
  return (uint32_t)abs(speed) * PWM_MAX / 100;
}

// ---------- L293D ----------
void L293DMotor::begin() {
  pinMode(_in1, OUTPUT);
  pinMode(_in2, OUTPUT);
  ledcAttach(_pwm, _freq, PWM_BITS);
  stop();
}

void L293DMotor::setSpeed(int speed) {
  speed = prepare(speed);
  if (speed > 0)      { digitalWrite(_in1, HIGH); digitalWrite(_in2, LOW);  }
  else if (speed < 0) { digitalWrite(_in1, LOW);  digitalWrite(_in2, HIGH); }
  else                { digitalWrite(_in1, LOW);  digitalWrite(_in2, LOW);  }  // coast
  ledcWrite(_pwm, toDuty(speed));
}

// ---------- BTS7960 ----------
void BTS7960Motor::begin() {
  ledcAttach(_rpwm, _freq, PWM_BITS);
  ledcAttach(_lpwm, _freq, PWM_BITS);
  stop();
}

void BTS7960Motor::setSpeed(int speed) {
  speed = prepare(speed);
  // Never drive both sides at once: one PWM is always 0.
  ledcWrite(_rpwm, speed > 0 ? toDuty(speed) : 0);
  ledcWrite(_lpwm, speed < 0 ? toDuty(speed) : 0);
}
