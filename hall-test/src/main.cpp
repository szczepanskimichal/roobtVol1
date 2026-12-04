#include <Arduino.h>
const int HALL_A = 41, HALL_B = 40, HALL_C = 39;

int readHall() {
  return digitalRead(HALL_A) | (digitalRead(HALL_B) << 1) | (digitalRead(HALL_C) << 2);
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  pinMode(HALL_A, INPUT_PULLUP);
  pinMode(HALL_B, INPUT_PULLUP);
  pinMode(HALL_C, INPUT_PULLUP);
  Serial.println("HALL TEST ready. Turn the wheel slowly by hand.");
}

void loop() {
  static int last = -1;
  int s = readHall();
  if (s != last) {
    Serial.printf("HALL A=%d B=%d C=%d  state=%d\n", s & 1, (s >> 1) & 1, (s >> 2) & 1, s);
    last = s;
  }
  delay(2);
}