#pragma once

#include <stdint.h>

// Station Wi-Fi shared by all Rover boards, stock Arduino-ESP32 only:
// all-channel scan + connect-by-signal joins the strongest AP for the SSID, the core's
// auto-reconnect re-joins after a drop, power save is off for latency, TX power stays default.

/** Configure STA mode and start joining ROVER_WIFI_SSID. Returns immediately. */
void rover_wifi_begin(const char *hostname);
/** STA_DISCONNECTED events since boot. */
uint32_t rover_wifi_disconnect_count();
/** Reason code (wifi_err_reason_t) of the last disconnect, 0 if none. */
uint8_t rover_wifi_last_disconnect_reason();
/** Last octet of the associated AP's BSSID, 0 if not associated. */
uint8_t rover_wifi_bssid_last_octet();
