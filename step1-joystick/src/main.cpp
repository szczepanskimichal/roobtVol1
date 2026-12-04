// ROVER-01 - Step 1: phone joystick over WiFi (no motors yet)
//
// The ESP32 creates its own WiFi network (Access Point) "ROVER-01".
// The phone connects to it and opens http://192.168.4.1
// The page shows a joystick and sends /drive?l=..&r=.. every 100 ms
// (left and right wheel speed, -100..100, tank mixing done on the phone).
// If no command arrives for 500 ms -> FAILSAFE: motors STOP.
//
// For now there are no motors: commands go to Serial Monitor and the RGB LED.
//   red        = failsafe (no phone / link lost)
//   dim white  = connected, standing still
//   green      = forward or turning (brighter = faster)
//   blue       = reverse

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>

// ---------- Settings ----------
const char *AP_SSID = "ROVER-01";
const char *AP_PASS = "rover1234";       // min. 8 characters

const uint8_t RGB_PIN = 48;              // onboard RGB LED (some DevKitC-1 v1.1: 38)
const uint32_t FAILSAFE_MS = 500;        // stop if no command for this long
const int DEADZONE = 5;                  // |speed| below this counts as 0

// ---------- State ----------
WebServer server(80);

int leftSpeed = 0;                       // -100..100
int rightSpeed = 0;                      // -100..100
uint32_t lastCmdMs = 0;                  // time of last /drive command
bool linkOk = false;                     // true while commands keep coming

// ---------- Web page (HTML + JavaScript) ----------
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no">
<title>ROVER-01</title>
<style>
  html, body { margin:0; height:100%; background:#111; color:#eee;
               font-family:sans-serif; touch-action:none; user-select:none;
               -webkit-user-select:none; overflow:hidden; }
  #wrap { display:flex; flex-direction:column; align-items:center;
          justify-content:center; height:100%; gap:18px; }
  h1 { margin:0; font-size:22px; letter-spacing:2px; }
  #base { position:relative; width:260px; height:260px; border-radius:50%;
          background:#222; border:3px solid #444; }
  #knob { position:absolute; width:100px; height:100px; border-radius:50%;
          background:#2a8; left:80px; top:80px; box-shadow:0 0 12px #000; }
  #info { font-family:monospace; font-size:18px; }
  #status { font-size:14px; }
  .ok { color:#4c4; } .bad { color:#e44; }
</style>
</head>
<body>
<div id="wrap">
  <h1>ROVER-01</h1>
  <div id="base"><div id="knob"></div></div>
  <div id="info">L=0 R=0</div>
  <div id="status" class="bad">connecting...</div>
</div>
<script>
const base = document.getElementById('base');
const knob = document.getElementById('knob');
const info = document.getElementById('info');
const statusEl = document.getElementById('status');
const R = 130, KNOB = 50, MAXR = R - KNOB;   // joystick geometry (px)
let jx = 0, jy = 0;                           // joystick -100..100 (up = +y)
let dragging = false, busy = false;

function moveKnob(px, py) {                   // px, py relative to center
  const d = Math.hypot(px, py);
  if (d > MAXR) { px = px * MAXR / d; py = py * MAXR / d; }
  knob.style.left = (R - KNOB + px) + 'px';
  knob.style.top  = (R - KNOB + py) + 'px';
  jx = Math.round(px / MAXR * 100);
  jy = Math.round(-py / MAXR * 100);
}
function fromEvent(e) {
  const r = base.getBoundingClientRect();
  moveKnob(e.clientX - (r.left + r.width / 2), e.clientY - (r.top + r.height / 2));
}
base.addEventListener('pointerdown', e => { dragging = true; base.setPointerCapture(e.pointerId); fromEvent(e); });
base.addEventListener('pointermove', e => { if (dragging) fromEvent(e); });
function release() { dragging = false; moveKnob(0, 0); }
base.addEventListener('pointerup', release);
base.addEventListener('pointercancel', release);

// Tank mixing: forward = both +, turn right = left faster, spin = opposite
function mix() {
  let l = jy + jx, r = jy - jx;
  const m = Math.max(Math.abs(l), Math.abs(r));
  if (m > 100) { l = l * 100 / m; r = r * 100 / m; }
  return [Math.round(l), Math.round(r)];
}

// Heartbeat: send every 100 ms, also 0/0, so the robot knows we are alive
setInterval(() => {
  const [l, r] = mix();
  info.textContent = 'L=' + l + ' R=' + r;
  if (busy) return;                           // previous request still pending
  busy = true;
  const ctrl = new AbortController();
  const t = setTimeout(() => ctrl.abort(), 400);
  fetch('/drive?l=' + l + '&r=' + r, { signal: ctrl.signal, cache: 'no-store' })
    .then(() => { statusEl.textContent = 'connected'; statusEl.className = 'ok'; })
    .catch(() => { statusEl.textContent = 'no link'; statusEl.className = 'bad'; })
    .finally(() => { clearTimeout(t); busy = false; });
}, 100);
</script>
</body>
</html>
)rawliteral";

// ---------- LED ----------
void setLed(uint8_t r, uint8_t g, uint8_t b) {
  rgbLedWrite(RGB_PIN, r, g, b);         // Arduino core 3.x+ built-in WS2812 driver
}

void updateLed() {
  if (!linkOk) {
    setLed(40, 0, 0);                    // red: failsafe
    return;
  }
  int speed = max(abs(leftSpeed), abs(rightSpeed));
  if (speed == 0) {
    setLed(6, 6, 6);                     // dim white: idle
    return;
  }
  uint8_t level = map(speed, 0, 100, 10, 255);
  if (leftSpeed <= 0 && rightSpeed <= 0) {
    setLed(0, 0, level);                 // blue: reverse
  } else {
    setLed(0, level, 0);                 // green: forward / turning
  }
}

// ---------- Motors (placeholder for step 2) ----------
void applyDrive(int l, int r) {
  if (l == leftSpeed && r == rightSpeed) return;   // print only on change
  leftSpeed = l;
  rightSpeed = r;
  Serial.printf("DRIVE L=%4d R=%4d\n", leftSpeed, rightSpeed);
  // Step 2: set PWM and direction for the motor driver here.
}

void stopMotors() {
  leftSpeed = 0;
  rightSpeed = 0;
  // Step 2: set PWM to 0 here.
}

// ---------- HTTP handlers ----------
int parseSpeed(const char *name) {
  int v = constrain(server.arg(name).toInt(), -100, 100);
  if (abs(v) < DEADZONE) v = 0;
  return v;
}

void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleDrive() {
  if (!server.hasArg("l") || !server.hasArg("r")) {
    server.send(400, "text/plain", "missing l or r");
    return;
  }
  int l = parseSpeed("l");
  int r = parseSpeed("r");
  lastCmdMs = millis();
  if (!linkOk) {
    linkOk = true;
    Serial.println("LINK: phone connected");
  }
  applyDrive(l, r);
  server.send(200, "text/plain", "OK");
}

void handleNotFound() {
  server.send(404, "text/plain", "not found");
}

// ---------- Setup / loop ----------
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println();
  Serial.println("ROVER-01 step 1: phone joystick over WiFi");

  setLed(40, 0, 0);                      // red until the phone connects

  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP(AP_SSID, AP_PASS)) {
    Serial.println("ERROR: WiFi AP failed to start");
  }
  WiFi.setSleep(false);                  // lower latency for control

  server.on("/", handleRoot);
  server.on("/drive", handleDrive);
  server.onNotFound(handleNotFound);
  server.begin();

  Serial.printf("WiFi AP started: %s  open http://%s\n",
                AP_SSID, WiFi.softAPIP().toString().c_str());
}

void loop() {
  server.handleClient();

  // Failsafe: no command for FAILSAFE_MS -> stop
  if (linkOk && millis() - lastCmdMs > FAILSAFE_MS) {
    linkOk = false;
    stopMotors();
    Serial.println("FAILSAFE: link lost, motors STOP");
  }

  // Refresh LED ~20 times per second
  static uint32_t lastLedMs = 0;
  if (millis() - lastLedMs >= 50) {
    lastLedMs = millis();
    updateLed();
  }
}
