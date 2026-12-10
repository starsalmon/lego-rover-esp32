#include "rover_wifi.h"

#include <WiFi.h>

#ifndef ROVER_WIFI_SSID
#define ROVER_WIFI_SSID ""
#endif
#ifndef ROVER_WIFI_PASS
#define ROVER_WIFI_PASS ""
#endif

namespace {
volatile uint32_t s_disconnects = 0;
volatile uint8_t s_last_reason = 0;
}  // namespace

void rover_wifi_begin(const char *hostname) {
  WiFi.persistent(false);
  WiFi.setHostname(hostname);
  WiFi.mode(WIFI_STA);
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);
  WiFi.onEvent(
      [](WiFiEvent_t, WiFiEventInfo_t info) {
        s_disconnects++;
        s_last_reason = info.wifi_sta_disconnected.reason;
      },
      ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  WiFi.begin(ROVER_WIFI_SSID, ROVER_WIFI_PASS);
}

uint32_t rover_wifi_disconnect_count() { return s_disconnects; }

uint8_t rover_wifi_last_disconnect_reason() { return s_last_reason; }

uint8_t rover_wifi_bssid_last_octet() {
  if (WiFi.status() != WL_CONNECTED) return 0;
  const uint8_t *b = WiFi.BSSID();
  return b ? b[5] : 0;
}
