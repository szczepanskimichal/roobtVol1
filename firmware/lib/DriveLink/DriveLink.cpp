#include "DriveLink.h"
#include <WiFi.h>
#include "JoystickPage.h"

void DriveLink::setupServer() {
  _server.on("/", [this]() { _server.send_P(200, "text/html", JOYSTICK_PAGE); });
  _server.on("/drive", [this]() { handleDrive(); });
  _server.onNotFound([this]() { _server.send(404, "text/plain", "not found"); });
  _server.begin();
}

bool DriveLink::beginStation(const char *ssid, const char *pass, int channel) {
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, pass, channel);
  Serial.printf("WiFi: joining %s", ssid);
  for (int i = 0; i < 100 && WiFi.status() != WL_CONNECTED; i++) { delay(100); Serial.print("."); }
  Serial.println();
  bool ok = WiFi.status() == WL_CONNECTED;
  setupServer();
  if (ok) Serial.printf("WiFi connected, server at http://%s\n", WiFi.localIP().toString().c_str());
  else    Serial.println("ERROR: WiFi not connected");
  return ok;
}

bool DriveLink::begin(const char *ssid, const char *pass) {
  WiFi.mode(WIFI_AP);
  bool ok = WiFi.softAP(ssid, pass);
  WiFi.setSleep(false);             // lower latency for control
  setupServer();

  if (ok) Serial.printf("WiFi AP started: %s  open http://%s\n",
                        ssid, WiFi.softAPIP().toString().c_str());
  else    Serial.println("ERROR: WiFi AP failed to start");
  return ok;
}

int DriveLink::parseSpeed(const char *name) {
  int v = constrain(_server.arg(name).toInt(), -100, 100);
  return abs(v) < _deadzone ? 0 : v;
}

void DriveLink::handleDrive() {
  if (!_server.hasArg("l") || !_server.hasArg("r")) {
    _server.send(400, "text/plain", "missing l or r");
    return;
  }
  int l = parseSpeed("l");
  int r = parseSpeed("r");
  _lastCmdMs = millis();
  if (!_linkOk) {
    _linkOk = true;
    Serial.println("LINK: phone connected");
  }
  if (l != _left || r != _right) {  // print only on change
    _left = l;
    _right = r;
    Serial.printf("DRIVE L=%4d R=%4d\n", _left, _right);
  }
  _server.send(200, "text/plain", _statusText);
}

void DriveLink::update() {
  _server.handleClient();
  if (_linkOk && millis() - _lastCmdMs > _failsafeMs) {
    _linkOk = false;
    _left = 0;
    _right = 0;
    Serial.println("FAILSAFE: link lost, motors STOP");
  }
}
