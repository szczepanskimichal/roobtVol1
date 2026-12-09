// Tiny driver for the Freenove 8x WS2812 ring (the star on top). Uses the ESP32 RMT, no library.
#ifndef STAR_RING_H
#define STAR_RING_H
#include <Arduino.h>

class StarRing {
public:
  static const int COUNT = 8;
  bool begin(int pin) {
    dataPin = pin;
    return rmtInit(pin, RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 10000000);  // 10 MHz = 100 ns per tick
  }
  void set(int i, uint8_t r, uint8_t g, uint8_t b) {
    if (i < 0 || i >= COUNT) return;
    rgb[i][0] = r; rgb[i][1] = g; rgb[i][2] = b;
  }
  void clear() { for (int i = 0; i < COUNT; i++) set(i, 0, 0, 0); }
  void show() {
    int n = 0;
    for (int i = 0; i < COUNT; i++) {
      uint8_t grb[3] = {rgb[i][1], rgb[i][0], rgb[i][2]};   // WS2812 wants green, red, blue
      for (int c = 0; c < 3; c++)
        for (int bit = 7; bit >= 0; bit--) {
          bool one = grb[c] & (1 << bit);
          bits[n].level0 = 1; bits[n].duration0 = one ? 8 : 4;   // high 0.8 / 0.4 us
          bits[n].level1 = 0; bits[n].duration1 = one ? 4 : 8;   // low  0.4 / 0.8 us
          n++;
        }
    }
    rmtWrite(dataPin, bits, n, RMT_WAIT_FOR_EVER);
  }
private:
  int dataPin = -1;
  uint8_t rgb[COUNT][3] = {};
  rmt_data_t bits[COUNT * 24];
};
