// ROVER-01 pad receiver (ESP32-32D).
// Reads a PS3 controller over Bluetooth and sends wheel speeds to the brain
// over a UART wire, 20 times per second:  "D,<left>,<right>\n"  (-100..100)
//
// Controls (default "car" mode):
//   R2 (pressure)   gas: the harder you press, the faster forward
//   L2 or SQUARE    reverse (pressure): the harder you press, the faster backwards
//   left stick X    steering; stick sideways without gas = turn on the spot
// "Stick" mode (press SELECT to switch):
//   left stick      drive (up = forward, sideways = turn), same as the phone
// Always:
//   X (cross)       STOP: robot stops and ignores the controls
//   START           release STOP
// Small inputs are made extra gentle (expo curve) for smooth slow driving.
// If the pad disconnects, nothing is sent and the brain's failsafe stops the robot.
//
// Pad pairing: a PS3 pad only connects to the "console" address stored in it.
// This board prints its own Bluetooth address at start ("Pair the pad to ...").
// Write that address into the pad with SixaxisPairTool (Windows, mini-USB cable).

#include <Arduino.h>
#include <Ps3Controller.h>

// Arduino core 4 frees the Bluetooth memory at boot unless a library says it
// needs it. The PS3 library does not say so, so we do it here.
extern "C" bool btClassicInUse(void) { return true; }
extern "C" bool bleInUse(void) { return true; }

// ---------- Settings ----------
const int UART_TX_PIN = 17;        // -> brain RX (Freenove GPIO 38)
const int UART_BAUD = 115200;
const int LED_PIN = 2;             // blue LED on most ESP32 DevKit boards
const int STICK_DEADZONE = 10;     // percent; sticks rarely sit exactly at 0
const uint32_t SEND_EVERY_MS = 50; // 20 Hz

bool stopLatched = false;
bool carMode = true;               // true = R2/L2 + steering, false = stick only

// Expo curve: 50% input -> 25% output, 100% -> 100%. Fine control at low speed.
int expo(int v) { return v * abs(v) / 100; }

// Pressure button 0..255 -> 0..100 with a small deadzone
int triggerToPercent(int raw) {
  int v = raw * 100 / 255;
  return v < 5 ? 0 : v;
}

void tankMix(int x, int y, int &l, int &r) {
  l = y + x;
  r = y - x;
  int m = max(abs(l), abs(r));
  if (m > 100) { l = l * 100 / m; r = r * 100 / m; }
}

int stickToPercent(int raw) {      // raw -128..127 -> -100..100 with deadzone
  int v = constrain(raw * 100 / 127, -100, 100);
  return abs(v) < STICK_DEADZONE ? 0 : v;
}

void onConnect() {
  Serial.println("PAD: connected");
  Ps3.setPlayer(1);
  stopLatched = false;
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(UART_BAUD, SERIAL_8N1, -1, UART_TX_PIN);   // TX only
  pinMode(LED_PIN, OUTPUT);

  Ps3.attachOnConnect(onConnect);
  if (!Ps3.begin()) {
    Serial.println("ERROR: Bluetooth did not start");
    return;
  }
  // Uses this board's own Bluetooth address (each ESP32 has a unique one).
  Serial.printf("PAD receiver ready. Pair the pad to %s (SixaxisPairTool)\n",
                Ps3.getAddress().c_str());
  Serial.println("Press the PS button on the pad.");
}

void loop() {
  static uint32_t lastSend = 0;
  static bool wasConnected = false;
  uint32_t now = millis();

  bool connected = Ps3.isConnected();
  if (wasConnected && !connected) Serial.println("PAD: disconnected");
  wasConnected = connected;

  // LED: off = no pad, on = pad connected, blinking = STOP latched
  digitalWrite(LED_PIN, connected && (!stopLatched || (now / 200) % 2));

  if (!connected || now - lastSend < SEND_EVERY_MS) return;
  lastSend = now;

  if (Ps3.data.button.cross)  { if (!stopLatched) Serial.println("PAD: STOP"); stopLatched = true; }
  if (Ps3.data.button.start)  { if (stopLatched) Serial.println("PAD: STOP released"); stopLatched = false; }

  // SELECT switches the mode (on press, not while held)
  static bool selectWas = false;
  bool selectNow = Ps3.data.button.select;
  if (selectNow && !selectWas) {
    carMode = !carMode;
    Serial.println(carMode ? "PAD: car mode (R2 gas, L2/SQUARE reverse, stick steers)"
                           : "PAD: stick mode (left stick drives)");
  }
  selectWas = selectNow;

  // Diagnostics: show the shoulder buttons whenever they change
  // (digital on/off and the pressure 0..255 of L2/R2).
  static int lastTrig = -1;
  int trig = Ps3.data.button.l1 | Ps3.data.button.l2 << 1 | Ps3.data.button.r1 << 2 |
             Ps3.data.button.r2 << 3 | (Ps3.data.analog.button.l2 / 32) << 4 |
             (Ps3.data.analog.button.r2 / 32) << 8;
  if (trig != lastTrig) {
    Serial.printf("BUTTONS L1=%d L2=%d (pressure %3d)  R1=%d R2=%d (pressure %3d)\n",
                  Ps3.data.button.l1, Ps3.data.button.l2, Ps3.data.analog.button.l2,
                  Ps3.data.button.r1, Ps3.data.button.r2, Ps3.data.analog.button.r2);
    lastTrig = trig;
  }

  int x = expo(stickToPercent(Ps3.data.analog.stick.lx));
  int y;
  if (carMode) {
    int gas = triggerToPercent(Ps3.data.analog.button.r2);
    // Reverse: L2 or SQUARE (both pressure sensitive). Square is a backup
    // because the left shoulder buttons on Michal's pad do not respond.
    int rev = triggerToPercent(max(Ps3.data.analog.button.l2, Ps3.data.analog.button.square));
    y = expo(gas - rev);
    // While driving, steering only bends the path (max half), so the robot
    // does not suddenly spin. Standing still: full turn on the spot.
    if (y != 0) x = x / 2;
  } else {
    y = expo(stickToPercent(-Ps3.data.analog.stick.ly));   // stick up gives negative ly
  }

  int l, r;
  tankMix(x, y, l, r);
  if (stopLatched) { l = 0; r = 0; }

  Serial2.printf("D,%d,%d\n", l, r);

  static int lastL = 999, lastR = 999;
  if (l != lastL || r != lastR) {
    Serial.printf("SEND L=%4d R=%4d\n", l, r);
    lastL = l; lastR = r;
  }
}
