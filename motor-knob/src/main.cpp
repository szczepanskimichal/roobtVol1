// ROVER-01 motor-knob + Christmas tree
// Motor: button = ON/OFF, knob (potentiometer) = speed.
// Tree:  3 LED groups (red, yellow, green), tree button = next effect.
#include <Arduino.h>

// ---------- Motor (L293D, same wires as lesson 2) ----------
const int PIN_PWM = 14;   // L293D pin 1 (EN1)
const int PIN_IN1 = 21;   // L293D pin 2
const int PIN_IN2 = 47;   // L293D pin 7
const int PIN_BUTTON = 2; // motor button: GPIO 2 <-> GND
const int PIN_KNOB   = 1; // potentiometer middle leg
const int MIN_POWER = 40; // % - below this the kit motor does not start

// ---------- Christmas tree ----------
const int TREE_PINS[3] = {42, 45, 46};  // red, yellow, green group
const int PIN_TREE_BUTTON = 0;          // tree button: GPIO 0 <-> GND (same as the BOOT button)
const int EFFECTS = 5;                  // 0 off, 1 on, 2 chase, 3 breathe, 4 twinkle
const char* EFFECT_NAMES[EFFECTS] = {"OFF", "ON", "CHASE", "BREATHE", "TWINKLE"};

bool motorOn = false;
int effect = 2;           // start with CHASE, so the tree lights up at power on

// Returns true once per press (200 ms against bouncing)
bool pressed(int pin, bool &last, unsigned long &lastTime) {
  bool now = digitalRead(pin);
  bool result = (now == LOW && last == HIGH && millis() - lastTime > 200);
  if (result) lastTime = millis();
  last = now;
  return result;
}

void setTree(int g, int brightness) {   // brightness 0..255
  ledcWrite(TREE_PINS[g], brightness);
}

void updateTree() {
  unsigned long t = millis();
  static unsigned long lastTwinkle = 0;
  if (effect == 4) {                                            // TWINKLE: new sparkles every 120 ms
    if (t - lastTwinkle < 120) return;
    lastTwinkle = t;
  }
  for (int g = 0; g < 3; g++) {
    int b = 0;
    if (effect == 1) b = 255;                                   // ON
    if (effect == 2) b = ((t / 400) % 3 == g) ? 255 : 0;        // CHASE: one group at a time
    if (effect == 3) {                                          // BREATHE: slow fade in and out
      int phase = (t / 8 + g * 85) % 512;
      b = phase < 256 ? phase : 511 - phase;
    }
    if (effect == 4) b = random(0, 4) == 0 ? 255 : 20;          // TWINKLE: random sparkles
    setTree(g, b);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_BUTTON, INPUT_PULLUP);       // not pressed = HIGH, pressed = LOW
  pinMode(PIN_TREE_BUTTON, INPUT_PULLUP);
  ledcAttach(PIN_PWM, 20000, 8);           // motor: 20 kHz, duty 0..255
  digitalWrite(PIN_IN1, HIGH);             // always forward
  digitalWrite(PIN_IN2, LOW);
  for (int g = 0; g < 3; g++) ledcAttach(TREE_PINS[g], 1000, 8);
  Serial.println("Ready: motor button + knob, tree button for effects");
}

void loop() {
  // 1. Motor button: toggles ON/OFF
  static bool lastM = HIGH; static unsigned long timeM = 0;
  if (pressed(PIN_BUTTON, lastM, timeM)) {
    motorOn = !motorOn;
    Serial.println(motorOn ? "Motor ON" : "Motor OFF");
  }

  // 2. Tree button: next effect
  static bool lastT = HIGH; static unsigned long timeT = 0;
  if (pressed(PIN_TREE_BUTTON, lastT, timeT)) {
    effect = (effect + 1) % EFFECTS;
    Serial.printf("Tree effect: %s\n", EFFECT_NAMES[effect]);
  }

  // 3. Knob: 0..4095 -> 0..100 %, then motor power
  int percent = map(analogRead(PIN_KNOB), 0, 4095, 0, 100);
  int power = 0;
  if (motorOn && percent > 2) power = map(percent, 3, 100, MIN_POWER, 100);
  ledcWrite(PIN_PWM, power * 255 / 100);

  // 4. Tree lights
  updateTree();

  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 1000) {
    lastPrint = millis();
    Serial.printf("knob %3d%%  power %3d%%  motor %s  tree %s\n",
                  percent, power, motorOn ? "ON" : "OFF", EFFECT_NAMES[effect]);
  }
  delay(10);
}
