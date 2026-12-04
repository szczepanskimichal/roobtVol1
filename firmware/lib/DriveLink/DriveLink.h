// DriveLink: phone joystick over WiFi with failsafe.
// ESP32 creates its own WiFi (Access Point) and serves the joystick page.
// left()/right() give wheel speeds -100..100. If no command arrives for
// failsafeMs, linkOk() becomes false and speeds drop to 0.
#pragma once
#include <Arduino.h>
#include <WebServer.h>

class DriveLink {
public:
  DriveLink(uint32_t failsafeMs = 500, int deadzone = 5)
    : _server(80), _failsafeMs(failsafeMs), _deadzone(deadzone) {}
  bool begin(const char *ssid, const char *pass);   // own WiFi (Access Point)
  bool beginStation(const char *ssid, const char *pass, int channel = 0);  // join a WiFi (Wokwi)
  void update();                    // call often in loop()
  bool linkOk() const { return _linkOk; }
  int left() const  { return _left; }
  int right() const { return _right; }
  WebServer &server() { return _server; }   // add your own pages later
  // Short text shown on the phone under the joystick (e.g. battery voltage)
  void setStatusText(const String &text) { _statusText = text; }
private:
  WebServer _server;
  uint32_t _failsafeMs;
  int _deadzone;
  int _left = 0, _right = 0;
  uint32_t _lastCmdMs = 0;
  bool _linkOk = false;
  String _statusText = "OK";
  int parseSpeed(const char *name);
  void handleDrive();
  void setupServer();
};
