// "Glade jul" (Norwegian Silent Night, words B.S. Ingemann 1840, melody F. Gruber 1818 - both public domain)
// Melody for a passive buzzer + karaoke lines for the LCD.
#pragma once
#include <Arduino.h>

// Note frequencies (one octave up, buzzers sound better high)
enum : uint16_t { N_C5 = 523, N_D5 = 587, N_E5 = 659, N_F5 = 698, N_G5 = 784, N_A5 = 880, N_B5 = 988,
                  N_C6 = 1047, N_D6 = 1175, N_E6 = 1319, N_F6 = 1397 };

struct Note { uint16_t freq; uint8_t eighths; };

const Note CAROL[] = {
  {N_G5,3},{N_A5,1},{N_G5,2},{N_E5,6},   {N_G5,3},{N_A5,1},{N_G5,2},{N_E5,6},       // Glade jul, hellige jul
  {N_D6,4},{N_D6,2},{N_B5,6},          {N_C6,4},{N_C6,2},{N_G5,6},              // Engler daler ned i skjul
  {N_A5,4},{N_A5,2},{N_C6,3},{N_B5,1},{N_A5,2},{N_G5,3},{N_A5,1},{N_G5,2},{N_E5,6},  // Hit de flyver med paradis gront
  {N_A5,4},{N_A5,2},{N_C6,3},{N_B5,1},{N_A5,2},{N_G5,3},{N_A5,1},{N_G5,2},{N_E5,6},  // hvor de ser hva for Gud er skjont
  {N_D6,4},{N_D6,2},{N_F6,3},{N_D6,1},{N_B5,2},{N_C6,6},{N_E6,6},                 // lonnlig iblant oss de gar
  {N_C6,3},{N_G5,1},{N_E5,2},{N_G5,3},{N_F5,1},{N_D5,2},{N_C5,12},                // lonnlig iblant oss de gar
};
const int CAROL_NOTES = sizeof(CAROL) / sizeof(CAROL[0]);
const int EIGHTH_MS = 230;     // tempo

// LCD line that starts at a note. \x02 = a with ring, \x03 = o with slash (own LCD characters)
struct Line { uint8_t note; const char* text; };
const Line LYRICS[] = {
  {0,  "Glade jul,"},      {4,  "hellige jul!"},
  {8,  "Engler daler"},    {11, "ned i skjul."},
  {14, "Hit de flyver"},   {18, "med paradis"},
  {22, "gr\x03nt, hvor de"}, {25, "ser hva for Gud"},
  {29, "er skj\x03nt,"},
  {32, "l\x03nnlig iblant"}, {36, "oss de g\x02r,"},
  {39, "l\x03nnlig iblant"}, {43, "oss de g\x02r."},
};
const int LYRIC_LINES = sizeof(LYRICS) / sizeof(LYRICS[0]);
