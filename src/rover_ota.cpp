#include "rover_ota.h"

#ifndef ROVER_WIFI_PASS
#define ROVER_WIFI_PASS ""
#endif

#if defined(ENABLE_OTA) && defined(ROVER_WIFI_SSID)

#include <ArduinoOTA.h>
#include <ESPmDNS.h>
#include <WiFi.h>

namespace {

constexpr uint32_t WIFI_CONNECT_MS = 30000;

}  // namespace

void RoverOta::_start_ota() {
  // Rebind on every successful association. ArduinoOTA.begin only on the first
  // connect left TCP 3232 dead after ASSOC_LEAVE (same fix as jazz 5ad1904).
  const bool rebind = _ota_started;
  if (!_ota_configured) {
    ArduinoOTA.setHostname(_hostname);
    // Optional upload password ? set ROVER_OTA_PASS in platformio_private.ini
#if defined(ROVER_OTA_PASS)
    ArduinoOTA.setPassword(ROVER_OTA_PASS);
#endif
    ArduinoOTA.onStart([this]() {
      _ota_busy = true;
      WiFi.setSleep(WIFI_PS_NONE);
      Serial.println("OTA start");
    });
    ArduinoOTA.onEnd([this]() {
      _ota_busy = false;
      Serial.println("OTA end ? rebooting");
    });
    ArduinoOTA.onError([this](ota_error_t err) {
      _ota_busy = false;
      Serial.printf("OTA err %u\n", err);
    });
    _ota_configured = true;
  } else {
    ArduinoOTA.end();
  }
  ArduinoOTA.begin();
  _ota_started = true;

  if (!rebind) {
    if (MDNS.begin(_hostname)) {
      MDNS.addService("arduino", "tcp", 3232);
    }
  }

  WiFi.localIP().toString().toCharArray(_ip, sizeof(_ip));
  _state = OtaState::kReady;
  Serial.printf("OTA %s ? http://%s.local  IP %s\n", rebind ? "rebound" : "ready", _hostname, _ip);
}

void RoverOta::begin(const char *hostname) {
  if (hostname && hostname[0]) {
    _hostname = hostname;
  }
  _state = OtaState::kConnecting;
  _connect_t0 = millis();
  _ip[0] = '\0';
  _wifi_up = false;

  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(_hostname);
  WiFi.begin(ROVER_WIFI_SSID, ROVER_WIFI_PASS);
  Serial.printf("OTA: WiFi connecting to \"%s\"...\n", ROVER_WIFI_SSID);
}

void RoverOta::beginConnected(const char *hostname) {
  if (hostname && hostname[0]) {
    _hostname = hostname;
  }
  _state = OtaState::kConnecting;
  _connect_t0 = millis();
  _ip[0] = '\0';
  // Force the next tick() to bind or rebind, even if Wi-Fi is already up.
  // T-Display calls begin() then later beginConnected() after micro-ROS
  // transport may have torn the first association down.
  _wifi_up = false;
}

void RoverOta::tick() {
  if (_state == OtaState::kDisabled) {
    return;
  }

  const bool wifi_up = (WiFi.status() == WL_CONNECTED);
  if (wifi_up) {
    if (!_wifi_up) {
      WiFi.setSleep(WIFI_PS_NONE);
      _start_ota();
      _wifi_up = true;
    }
    if (_ota_started) {
      ArduinoOTA.handle();
    }
    return;
  }

  if (_wifi_up) {
    _wifi_up = false;
    if (_state == OtaState::kReady) {
      _state = OtaState::kConnecting;
    }
  }
  if (_state == OtaState::kConnecting && !_ota_started && _connect_t0 &&
      (millis() - _connect_t0 > WIFI_CONNECT_MS)) {
    // Keep waiting. A hard kFailed used to block OTA for the rest of the boot
    // if Wi-Fi came up after 30 s.
    Serial.println("OTA: WiFi not up yet ? will bind when it is");
    _connect_t0 = millis();  // retry message at most every 30 s
  }
}

#else

void RoverOta::begin(const char *hostname) {
  if (hostname && hostname[0]) {
    _hostname = hostname;
  }
#if defined(ENABLE_OTA) && !defined(ROVER_WIFI_SSID)
  Serial.println("OTA: set ROVER_WIFI_SSID in platformio_private.ini");
#endif
}

void RoverOta::beginConnected(const char *hostname) { begin(hostname); }

void RoverOta::tick() {}

void RoverOta::_start_ota() {}

#endif
