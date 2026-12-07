#include "rover_batt_http.h"

#include <WebServer.h>
#include <math.h>
#include <WiFi.h>

#include "wifi_roam.h"

namespace {

// Same 2S pack scale as fleet-ha (v_empty=6.2, v_full=8.3).
constexpr float kEmptyV = 6.2f;
constexpr float kFullV = 8.3f;

WebServer *s_srv = nullptr;
float s_volts = 0.0f;

int percent_from_v(float v) {
  if (v <= 0.5f || kFullV <= kEmptyV) {
    return -1;
  }
  int p = static_cast<int>(lroundf((v - kEmptyV) / (kFullV - kEmptyV) * 100.0f));
  if (p < 0) p = 0;
  if (p > 100) p = 100;
  return p;
}

void handle_battery() {
  const int p = percent_from_v(s_volts);
  char buf[96];
  if (p < 0) {
    s_srv->send(503, "application/json", "{\"ok\":false}");
    return;
  }
  snprintf(buf, sizeof(buf), "{\"ok\":true,\"percent\":%d,\"voltage\":%.2f}", p, s_volts);
  s_srv->send(200, "application/json", buf);
}

// Link-manager diagnostics. GET /wifi: link state. POST /wifi/drop: drop the association once so a
// parked reconnect test can confirm the re-join (no motion involved).
void handle_wifi() {
  char buf[256];
  const uint8_t *b = WiFi.BSSID();
  snprintf(buf, sizeof(buf),
           "{\"up\":%d,\"rssi\":%d,\"ch\":%d,\"bssid\":\"%02X\",\"epoch\":%lu,\"reason\":%u,\"disc\":%lu,\"avg\":%d,\"roams\":%lu,\"uptime_ms\":%lu}",
           (int)rover_wifi_link_up(), WiFi.RSSI(), (int)WiFi.channel(), b ? b[5] : 0,
           (unsigned long)rover_wifi_link_epoch(), (unsigned)rover_wifi_link_last_reason(),
           (unsigned long)rover_wifi_disconnect_count(), rover_wifi_roam_rssi_avg(),
           (unsigned long)rover_wifi_roam_count(), (unsigned long)millis());
  s_srv->send(200, "application/json", buf);
}

// POST /wifi/prefer?b=16 (hex last octet): debug, scan once and roam to that AP.
void handle_wifi_prefer() {
  const String a = s_srv->arg("b");
  const long v = strtol(a.c_str(), nullptr, 16);
  if (a.length() == 0 || v <= 0 || v > 255) { s_srv->send(400, "text/plain", "b=<hex last octet>"); return; }
  s_srv->send(200, "text/plain", rover_wifi_roam_prefer((uint8_t)v) ? "prefer queued" : "busy");
}

void handle_wifi_drop() {
  s_srv->send(200, "application/json", "{\"ok\":true,\"drop\":true}");
  delay(50);
  rover_wifi_link_test_drop();
}

}  // namespace

void rover_batt_http_begin() {
  if (s_srv != nullptr) {
    return;
  }
  s_srv = new WebServer(80);
  s_srv->on("/battery", HTTP_GET, handle_battery);
  s_srv->on("/wifi", HTTP_GET, handle_wifi);
  s_srv->on("/wifi/drop", HTTP_POST, handle_wifi_drop);
  s_srv->on("/wifi/prefer", HTTP_POST, handle_wifi_prefer);
  s_srv->begin();
  Serial.println("battery HTTP /battery on :80");
}

void rover_batt_http_tick(float voltage) {
  s_volts = voltage;
  if (s_srv != nullptr) {
    s_srv->handleClient();
  }
}
