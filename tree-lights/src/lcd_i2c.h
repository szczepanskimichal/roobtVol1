// Tiny driver for LCD1602 with I2C backpack (PCF8574). No extra library needed.
#pragma once
#include <Arduino.h>
#include <Wire.h>

class LcdI2C {
public:
  // Looks for the LCD on any I2C address. Tries the two wires both ways (swapped SDA/SCL too).
  bool begin(int sda, int scl) {
    addr = 0;
    for (int attempt = 0; attempt < 2 && !addr; attempt++) {
      sdaPin = attempt ? scl : sda;
      sclPin = attempt ? sda : scl;
      Wire.end();
      Wire.begin(sdaPin, sclPin);
      Wire.setTimeOut(10);
      for (uint8_t a = 0x08; a < 0x78; a++) {
        Wire.beginTransmission(a);
        uint8_t err = Wire.endTransmission();
        if (err == 0) { addr = a; break; }
        if (err == 5) break;          // bus stuck (timeout): stop, do not freeze the tree
      }
    }
    if (!addr) return false;
    delay(50);
    write4(0x30); delay(5); write4(0x30); delay(1); write4(0x30); write4(0x20);  // 4-bit mode
    command(0x28);   // 2 lines, 5x8 font
    command(0x0C);   // display on, no cursor
    command(0x06);   // move right after each char
    clear();
    return true;
  }
  void clear() { command(0x01); delay(2); }
  void setCursor(uint8_t col, uint8_t row) { command(0x80 | (col + (row ? 0x40 : 0))); }
  void print(const char* s) { while (*s) data(*s++); }
  void write(uint8_t c) { data(c); }
  // Own character (0..7) from 8 rows of 5 pixels
  void createChar(uint8_t slot, const uint8_t rows[8]) {
    command(0x40 | (slot << 3));
    for (int i = 0; i < 8; i++) data(rows[i]);
  }
  uint8_t address() const { return addr; }
  int sda() const { return sdaPin; }
  int scl() const { return sclPin; }
private:
  uint8_t addr = 0;
  int sdaPin = -1, sclPin = -1;
  static const uint8_t BL = 0x08, EN = 0x04, RS = 0x01;
  void expander(uint8_t v) { Wire.beginTransmission(addr); Wire.write(v | BL); Wire.endTransmission(); }
  void write4(uint8_t v) { expander(v); expander(v | EN); delayMicroseconds(1); expander(v & ~EN); delayMicroseconds(50); }
  void send(uint8_t v, uint8_t mode) { write4((v & 0xF0) | mode); write4(((v << 4) & 0xF0) | mode); }
  void command(uint8_t v) { send(v, 0); }
  void data(uint8_t v) { send(v, RS); }
};
