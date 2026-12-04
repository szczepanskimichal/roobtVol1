// ROVER-01 brain firmware.
// Modules live in lib/ (reusable in other projects), settings in include/config.h.
//   DriveLink  - phone joystick over WiFi + failsafe
//   StatusLed  - onboard RGB LED shows state
//   Motor      - L293DMotor now, BTS7960Motor for the mower motors later
//   BatteryMonitor - battery voltage, auto-STOP when low
//   UartDriveLink  - PS3 pad via ESP32-32D receiver (has priority over the phone)
//   LocalJoystick  - kit analog joystick (used in the Wokwi simulation)

#include <Arduino.h>
#include "config.h"
#include "DriveLink.h"
#include "StatusLed.h"
#include "Motor.h"
#include "BatteryMonitor.h"
#include "UartDriveLink.h"
#include "LocalJoystick.h"

DriveLink phone(FAILSAFE_MS, DEADZONE);
StatusLed led(RGB_PIN);
#if FEATURE_PAD
  UartDriveLink pad(Serial1, FAILSAFE_MS);
#endif
#if FEATURE_LOCAL_JOY
  LocalJoystick joy(PIN_JOY_X, PIN_JOY_Y, JOY_INVERT_X, JOY_INVERT_Y);
#endif
#if FEATURE_BATTERY
  BatteryMonitor battery(PIN_BATTERY, BATTERY_RATIO, BATTERY_LOW_V);
#endif

#if FEATURE_MOTORS
  #if MOTOR_DRIVER_BTS7960
    BTS7960Motor leftMotor(PIN_LEFT_PWM, PIN_LEFT_IN1);
    BTS7960Motor rightMotor(PIN_RIGHT_PWM, PIN_RIGHT_IN1);
  #else
    L293DMotor leftMotor(PIN_LEFT_PWM, PIN_LEFT_IN1, PIN_LEFT_IN2);
    L293DMotor rightMotor(PIN_RIGHT_PWM, PIN_RIGHT_IN1, PIN_RIGHT_IN2);
  #endif
#endif

// Soft start: move "current" towards "target" by at most maxStep.
float rampTowards(float current, int target, float maxStep) {
  if (current < target) return min(current + maxStep, (float)target);
  if (current > target) return max(current - maxStep, (float)target);
  return current;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println("ROVER-01 brain starting");

  led.set(40, 0, 0);                // red until the phone connects

#if FEATURE_MOTORS
  leftMotor.begin();
  rightMotor.begin();
  // leftMotor.setInverted(true);   // uncomment if a motor spins the wrong way
  Serial.printf("Motors: ON, max power %d%%\n", MAX_SPEED);
#else
  Serial.println("Motors: OFF (FEATURE_MOTORS = 0)");
#endif

#if FEATURE_BATTERY
  battery.begin();
#endif
#if FEATURE_PAD
  pad.begin(PIN_PAD_RX);
  Serial.println("PS3 pad input: ON (pad has priority over phone)");
#endif

#if FEATURE_LOCAL_JOY
  joy.begin();
#endif

#ifdef SIMULATION
  Serial.println("SIMULATION (Wokwi): joining Wokwi-GUEST instead of own WiFi");
  phone.beginStation("Wokwi-GUEST", "", 6);
#else
  phone.begin(AP_SSID, AP_PASS);
#endif
}

// Maps gas -100..100 to motor power: 0 stays 0, the slightest gas already gives
// MIN_POWER (enough torque to start), full gas gives MAX_SPEED.
static int scaleSpeed(int t) {
  if (t == 0) return 0;
  int mag = abs(t);
  int minP = min(MIN_POWER, MAX_SPEED);
  int out = minP + (mag - 1) * (MAX_SPEED - minP) / 99;
  return t > 0 ? out : -out;
}

void loop() {
  phone.update();
#if FEATURE_PAD
  pad.update();
  bool padActive = pad.linkOk();
#else
  bool padActive = false;
#endif

  bool batteryLow = false;
#if FEATURE_BATTERY
  battery.update();
  batteryLow = battery.low();
  char txt[32];
  if (!battery.connected())  snprintf(txt, sizeof(txt), "battery: USB only");
  else if (batteryLow)       snprintf(txt, sizeof(txt), "battery LOW %.1f V", battery.volts());
  else                       snprintf(txt, sizeof(txt), "battery %.1f V", battery.volts());
  phone.setStatusText(txt);
#endif

  // Run motors and LED 50 times per second
  static uint32_t lastTick = 0;
  uint32_t now = millis();
  if (now - lastTick < 20) return;
  float dt = (now - lastTick) / 1000.0f;
  lastTick = now;

  // Pick the source: pad first, then phone, then wired joystick.
  // Radio links give 0 when lost; the wired joystick is always "linked".
  bool linkOk = padActive || phone.linkOk();
  int targetL = 0, targetR = 0;
#if FEATURE_PAD
  if (padActive) { targetL = pad.left(); targetR = pad.right(); }
  else
#endif
  if (phone.linkOk()) { targetL = phone.left(); targetR = phone.right(); }
#if FEATURE_LOCAL_JOY
  else {
    joy.update();
    linkOk = true;
    targetL = joy.left();
    targetR = joy.right();
  }
#endif
  // Power limit: joystick 100% -> MAX_SPEED % on the motor
  int limitL = scaleSpeed(targetL);
  int limitR = scaleSpeed(targetR);

#if FEATURE_MOTORS
  static float outL = 0, outR = 0;
  if (!linkOk || batteryLow) {
    outL = outR = 0;                // failsafe or empty battery: stop at once
  } else {
    float step = RAMP_PER_SEC * dt;
    outL = rampTowards(outL, limitL, step);
    outR = rampTowards(outR, limitR, step);
  }
  leftMotor.setSpeed((int)outL);
  rightMotor.setSpeed((int)outR);
#endif

  if (batteryLow) {
    led.set((now / 250) % 2 ? 40 : 0, 0, (now / 250) % 2 ? 40 : 0);  // blinking purple
  } else {
    led.showDrive(linkOk, targetL, targetR);
  }
}
