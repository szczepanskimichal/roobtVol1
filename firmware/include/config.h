// ROVER-01 configuration: features and pins in ONE place.
// To start a new lesson: switch its feature on here and wire the pins below.
#pragma once

// ---------- Features (1 = on, 0 = off) ----------
#define FEATURE_MOTORS   1   // lesson 2: DC motor(s) on L293D
#define MOTOR_DRIVER_L293D   1   // kit L293D chip (small motors, up to ~0.6 A)
#define MOTOR_DRIVER_BTS7960 0   // 2x BTS7960 (mower motors, stage 4)

// ---------- Battery (Makita 18 V) ----------
#define FEATURE_BATTERY   1
#define PIN_BATTERY       3         // ADC pin, divider 10k (to +) / 1k (to GND)
#define BATTERY_RATIO     11.0f     // (10k + 1k) / 1k; tune if Serial shows wrong volts
#define BATTERY_LOW_V     15.0f     // Makita 5 cells x 3.0 V: stop below this

// ---------- PS3 pad (via ESP32-32D receiver, UART wire) ----------
#ifdef SIMULATION
  #define FEATURE_PAD     0         // no PS3 pad in the simulator
#else
  #define FEATURE_PAD     1
#endif
#define PIN_PAD_RX        38        // <- TX (GPIO 17) of the ESP32-32D. Freenove: SD card pin, unused.
                                    //    DevKitC-1 v1.1 has its RGB LED on 38: pick another pin there.

// ---------- Kit analog joystick (wired) ----------
#if defined(SIMULATION)
  #define FEATURE_LOCAL_JOY 1       // Wokwi: drive with the joystick part
  #define PIN_JOY_X         4       // camera pins, free in simulation only
  #define PIN_JOY_Y         5
  #define JOY_INVERT_X      true    // Wokwi joystick: HORZ is 0 when pushed right
  #define JOY_INVERT_Y      false   // flip if up/down is mirrored
#else
  #define FEATURE_LOCAL_JOY 0       // lesson 6: pins to be chosen then
#endif

// ---------- WiFi ----------
#define AP_SSID "ROVER-01"
#define AP_PASS "rover1234"          // min. 8 characters

// ---------- Safety ----------
#define FAILSAFE_MS   500           // stop if no command for this long
#define DEADZONE      5             // |speed| below this counts as 0
#define RAMP_PER_SEC  250           // max speed change per second (soft start)
#define MAX_SPEED     80            // limit motor power in %. 25 = mower motor on L293D from Makita 18 V
#define MIN_POWER     40            // power for the slightest gas, so the motor does not stall at start (0 = off)

// ---------- Pins ----------
// Freenove camera uses GPIO 4-13 and 15-18, SD card 38-40, so we avoid them.
// The same pins work on DevKitC-1, so wiring stays identical on both boards.
#if defined(BOARD_FREENOVE) || defined(SIMULATION)
  #define RGB_PIN 48
#elif defined(BOARD_DEVKITC)
  #define RGB_PIN 48                // some DevKitC-1 v1.1 boards: 38
#else
  #error "Select a board environment (freenove or devkitc) in platformio.ini"
#endif

// Left motor  (L293D: EN1 pin 1, IN1 pin 2, IN2 pin 7)
#define PIN_LEFT_PWM   14
#define PIN_LEFT_IN1   21
#define PIN_LEFT_IN2   47
// Right motor (L293D: EN2 pin 9, IN3 pin 10, IN4 pin 15)
#define PIN_RIGHT_PWM  1
#define PIN_RIGHT_IN1  2
#define PIN_RIGHT_IN2  42

// Battery sense: GPIO 3, pad UART RX: GPIO 38 (see above)

// Reserved for next lessons (not used yet):
//   HC-SR04  TRIG 41, ECHO 40 (via voltage divider, SD card not used)
//   Buzzer   39
//   I2C (LCD1602 + MPU6050)  SDA 3, SCL 46  -> to be confirmed in that lesson
