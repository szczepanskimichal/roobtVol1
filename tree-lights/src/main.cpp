// ROVER-01 tree-lights: cardboard Christmas tree
// 4 LED sides, star ring on top, LCD messages on the side, buzzer carol. Short press = next effect, hold = carol. Knob = speed.
// Stepper 28BYJ-48 (ULN2003): tree turns half a turn, waits, turns back (cables stay safe).
#include <Arduino.h>
#include "driver/gpio.h"
#include "lcd_i2c.h"
#include "star_ring.h"
#include "carol.h"

const int GROUPS = 4;
const int TREE_PINS[GROUPS] = {42, 45, 46, 40};  // red, yellow, green, blue (each via 4x 10k in parallel)
const int PIN_BUTTON = 2;               // button: GPIO 2 <-> GND
const int PIN_KNOB   = 1;               // potentiometer middle leg (outer legs: 3.3V and GND)

// ---------- LCD1602 I2C on the side of the tree ----------
const int PIN_SDA = 3;    // LCD SDA
const int PIN_SCL = 39;   // LCD SCL
LcdI2C lcd;
bool lcdOk = false;
// Own characters: tree, star, Norwegian letters
const uint8_t CH_TREE[8] = {0x04,0x0E,0x0E,0x1F,0x0E,0x1F,0x04,0x00};
const uint8_t CH_STAR[8] = {0x04,0x15,0x0E,0x1F,0x0E,0x15,0x04,0x00};
const uint8_t CH_AA[8]   = {0x04,0x0A,0x04,0x0E,0x01,0x0F,0x0F,0x00};  // small a with ring
const uint8_t CH_OE[8]   = {0x00,0x01,0x0E,0x15,0x15,0x0E,0x10,0x00};  // small o with slash

// Messages shown one after another. \x02 = a with ring, \x03 = o with slash
const char* MESSAGES[][2] = {
  {"   God Jul!",     "Godt nytt \x02r!"},
  {"Riktig god jul", "til alle!"},
  {"Hold knappen",   "for julesang!"},
  {"Kaffe og",       "pepperkaker?"},
};
const int MESSAGE_COUNT = sizeof(MESSAGES) / sizeof(MESSAGES[0]);
const unsigned long MESSAGE_MS = 4000;
bool singing = false;             // true while the carol plays (LCD shows the words)

// Prints text, turning \x01..\x07 into own characters
void lcdLine(uint8_t row, const char* text) {
  lcd.setCursor(0, row);
  int n = 0;
  for (; text[n] && n < 16; n++) lcd.write((uint8_t)text[n]);
  for (; n < 16; n++) lcd.write(' ');   // clear the rest of the row
}

void updateLcd() {
  if (!lcdOk || singing) return;
  static unsigned long lastChange = 0;
  static unsigned long lastBlink = 0;
  static int message = -1;
  static bool on = false;
  if (message < 0 || millis() - lastChange > MESSAGE_MS) {   // next message
    lastChange = millis();
    message = (message + 1) % MESSAGE_COUNT;
    lcdLine(0, MESSAGES[message][0]);
    lcdLine(1, MESSAGES[message][1]);
  }
  if (message == 0 && millis() - lastBlink > 700) {          // blinking stars + trees
    lastBlink = millis();
    on = !on;
    lcd.setCursor(1, 0);  lcd.write(on ? 1 : 0);
    lcd.setCursor(13, 0); lcd.write(on ? 0 : 1);
  }
}

// Finds the LCD and loads own characters. Called at start and again every 3 s until found.
void connectLcd() {
  lcdOk = lcd.begin(PIN_SDA, PIN_SCL);
  if (!lcdOk) return;
  lcd.createChar(0, CH_TREE);
  lcd.createChar(1, CH_STAR);
  lcd.createChar(2, CH_AA);
  lcd.createChar(3, CH_OE);
  Serial.printf("LCD found at 0x%02X (SDA=%d SCL=%d)\n", lcd.address(), lcd.sda(), lcd.scl());
}

// ---------- Buzzer carol ----------
const int PIN_BUZZER = 4;

void startCarol() {
  singing = true;
  Serial.println("Carol: Glade jul");
  if (lcdOk) { lcdLine(0, ""); lcdLine(1, ""); }
}

void stopCarol() {
  singing = false;
  ledcWriteTone(PIN_BUZZER, 0);
  Serial.println("Carol: end");
}

// Plays the carol note by note without blocking LEDs and motor
void updateCarol() {
  static int note = -1;
  static unsigned long noteEnd = 0;
  static bool inGap = false;
  if (!singing) { note = -1; return; }
  unsigned long now = millis();
  if (note >= 0 && now < noteEnd) return;
  if (note >= 0 && !inGap) {                 // short silence between notes
    ledcWriteTone(PIN_BUZZER, 0);
    inGap = true;
    noteEnd = now + 30;
    return;
  }
  inGap = false;
  note++;
  if (note >= CAROL_NOTES) { stopCarol(); return; }
  ledcWriteTone(PIN_BUZZER, CAROL[note].freq);
  noteEnd = now + CAROL[note].eighths * EIGHTH_MS - 30;
  for (int i = 0; i < LYRIC_LINES; i++) {    // new words on the LCD: old line moves up
    if (LYRICS[i].note == note && lcdOk) {
      lcdLine(0, i > 0 ? LYRICS[i - 1].text : "  ~ Glade jul ~");
      lcdLine(1, LYRICS[i].text);
    }
  }
}

// ---------- Star on top: 8x WS2812 ring ----------
const int PIN_STAR = 38;          // ring IN / S pin (ring power: 5V and GND)
const uint8_t STAR_MAX = 60;      // brightness limit 0..255 (eyes + USB power)
StarRing star;
int speedPercent();   // defined below
extern int effect;    // defined below

// Golden star with a white sparkle running around. Knob sets the speed.
void updateStar() {
  static unsigned long last = 0;
  static int head = 0;
  unsigned long stepMs = map(speedPercent(), 10, 100, 250, 50);
  if (millis() - last < stepMs) return;
  last = millis();
  head = (head + 1) % StarRing::COUNT;
  for (int i = 0; i < StarRing::COUNT; i++) {
    if (effect == 4) { star.set(i, 0, 0, 0); continue; }          // OFF effect = star off too
    int dist = (head - i + StarRing::COUNT) % StarRing::COUNT;     // 0 = sparkle, 1 = its tail
    if (dist == 0)      star.set(i, STAR_MAX, STAR_MAX, STAR_MAX);          // white sparkle
    else if (dist == 1) star.set(i, STAR_MAX, STAR_MAX * 2 / 3, STAR_MAX / 5);
    else                star.set(i, STAR_MAX / 2, STAR_MAX / 3, 0);        // gold
  }
  star.show();
}

// ---------- Stepper 28BYJ-48 on ULN2003 board ----------
const int MOTOR_PINS[4] = {14, 21, 47, 41};   // ULN2003 IN1, IN2, IN3, IN4
const long STEPS_PER_TURN = 4096;             // half-steps for one full turn
const long TURN_STEPS = STEPS_PER_TURN / 2;   // half a turn each way
const unsigned long PAUSE_MS = 3000;          // wait at each end
// Half-step pattern: which of the 4 coils are on
const uint8_t PATTERN[8][4] = {
  {1,0,0,0},{1,1,0,0},{0,1,0,0},{0,1,1,0},{0,0,1,0},{0,0,1,1},{0,0,0,1},{1,0,0,1}};

const int EFFECTS = 5;
const char* EFFECT_NAMES[EFFECTS] = {"CHASE", "BREATHE", "TWINKLE", "ALL ON", "OFF"};
int effect = 0;                         // start with CHASE

// Knob 0..100 % -> speed factor: left = slow, right = fast
int speedPercent() {
  return map(analogRead(PIN_KNOB), 0, 4095, 10, 100);
}

void setGroup(int g, int brightness) {  // brightness 0..255
  ledcWrite(TREE_PINS[g], brightness);
}

void updateTree() {
  static unsigned long clock = 0;       // "tree time", runs faster when knob is up
  static unsigned long lastMs = millis();
  unsigned long now = millis();
  clock += (now - lastMs) * speedPercent() / 50;
  lastMs = now;

  if (effect == 0) {                    // CHASE: one colour after another
    int active = (clock / 400) % GROUPS;
    for (int g = 0; g < GROUPS; g++) setGroup(g, g == active ? 255 : 0);
  }
  if (effect == 1) {                    // BREATHE: slow fade, colours shifted
    for (int g = 0; g < GROUPS; g++) {
      int phase = (clock / 6 + g * 128) % 512;
      setGroup(g, phase < 256 ? phase : 511 - phase);
    }
  }
  if (effect == 2) {                    // TWINKLE: random sparkles
    static unsigned long lastTwinkle = 0;
    if (clock - lastTwinkle > 150) {
      lastTwinkle = clock;
      for (int g = 0; g < GROUPS; g++) setGroup(g, random(0, 3) == 0 ? 255 : 15);
    }
  }
  if (effect == 3) for (int g = 0; g < GROUPS; g++) setGroup(g, 255);   // ALL ON
  if (effect == 4) for (int g = 0; g < GROUPS; g++) setGroup(g, 0);     // OFF
}

// Moves the tree one small step when it is time (never blocks the LEDs)
void updateMotor() {
  static long position = 0;           // steps from start
  static int direction = 1;           // 1 = turn, -1 = turn back
  static int phase = 0;               // 0..7 in PATTERN
  static unsigned long lastStep = 0;
  static unsigned long pauseUntil = 0;
  unsigned long now = millis();

  if (now < pauseUntil) return;
  // Knob: left = slow (8 ms per step), right = faster (2 ms per step)
  unsigned long stepMs = map(speedPercent(), 10, 100, 8, 2);
  if (now - lastStep < stepMs) return;
  lastStep = now;

  phase = (phase + direction + 8) % 8;
  for (int i = 0; i < 4; i++) digitalWrite(MOTOR_PINS[i], PATTERN[phase][i]);
  position += direction;

  if (position >= TURN_STEPS || position <= 0) {   // reached an end
    direction = -direction;
    pauseUntil = now + PAUSE_MS;
    for (int i = 0; i < 4; i++) digitalWrite(MOTOR_PINS[i], LOW);  // coils off: cool and quiet
    Serial.println(direction > 0 ? "Tree: turning" : "Tree: turning back");
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_BUTTON, INPUT_PULLUP);    // not pressed = HIGH, pressed = LOW
  for (int g = 0; g < GROUPS; g++) {
    ledcAttach(TREE_PINS[g], 1000, 8);
    // Weakest pin drive: protects LEDs (and the pin) when no 220 ohm resistor is used
    gpio_set_drive_capability((gpio_num_t)TREE_PINS[g], GPIO_DRIVE_CAP_0);
  }
  for (int i = 0; i < 4; i++) pinMode(MOTOR_PINS[i], OUTPUT);
  if (!star.begin(PIN_STAR)) Serial.println("Star ring init failed");
  star.clear(); star.show();

  ledcAttach(PIN_BUZZER, 2000, 8);
  ledcWriteTone(PIN_BUZZER, 0);

  connectLcd();
  Serial.println("Tree ready: short press = next effect, hold 1 s = carol, knob = speed");
}

void loop() {
  // Button: short press = next effect, hold 1 s = start/stop the carol
  static bool wasDown = false;
  static unsigned long downSince = 0;
  static bool longDone = false;
  bool down = digitalRead(PIN_BUTTON) == LOW;
  if (down && !wasDown) { downSince = millis(); longDone = false; }
  if (down && !longDone && millis() - downSince > 1000) {
    longDone = true;
    if (singing) stopCarol(); else startCarol();
  }
  if (!down && wasDown && !longDone && millis() - downSince > 30) {
    effect = (effect + 1) % EFFECTS;
    Serial.printf("Effect: %s\n", EFFECT_NAMES[effect]);
  }
  wasDown = down;

  updateTree();
  updateMotor();
  updateLcd();
  static unsigned long lastLcdTry = 0;
  if (!lcdOk && millis() - lastLcdTry > 3000) { lastLcdTry = millis(); connectLcd(); }
  updateStar();
  updateCarol();

  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 1000) {
    lastPrint = millis();
    if (lcdOk) Serial.printf("effect %s  speed %d%%  LCD OK 0x%02X (SDA=%d SCL=%d)\n",
                             EFFECT_NAMES[effect], speedPercent(), lcd.address(), lcd.sda(), lcd.scl());
    else Serial.printf("effect %s  speed %d%%  LCD NOT FOUND: no I2C device on pins 3/39, check wires\n",
                       EFFECT_NAMES[effect], speedPercent());
  }
  delay(1);
}
