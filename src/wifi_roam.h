#pragma once

#include <stdint.h>

#ifndef ROVER_WIFI_ROAM_RSSI_TRIGGER_DBM
#define ROVER_WIFI_ROAM_RSSI_TRIGGER_DBM (-70)
#endif
#ifndef ROVER_WIFI_ROAM_HYSTERESIS_DB
#define ROVER_WIFI_ROAM_HYSTERESIS_DB (8)
#endif
#ifndef ROVER_WIFI_ROAM_CHECK_MS
#define ROVER_WIFI_ROAM_CHECK_MS (10000U)
#endif
#ifndef ROVER_WIFI_ROAM_MIN_INTERVAL_MS
#define ROVER_WIFI_ROAM_MIN_INTERVAL_MS (30000U)
#endif

/** STA policy shared by drive + Pro S3: scan/sort, PS off, optional 802.11k/v. */
void rover_wifi_sta_common_setup(int tx_power_wifi_enum);
/** Call once after WiFi.mode(WIFI_STA) with the rover SSID credentials. */
void rover_wifi_roam_init(const char* ssid, const char* pass);
/** Block app-level roam scans/roams (e.g. fleet PS4 link active). */
void rover_wifi_roam_set_suppress(bool suppress);
/** Non-blocking periodic roam check — call from main loop. */
void rover_wifi_roam_tick(uint32_t now_ms);
uint32_t rover_wifi_roam_count();
/** Last octet of current BSSID, or 0 if unknown. */
uint8_t rover_wifi_bssid_last_octet();
/** Diagnostics: SCAN_DONE events (any source), app roam scans started, STA disconnects. */
uint32_t rover_wifi_scan_done_count();
uint32_t rover_wifi_app_scan_count();
uint32_t rover_wifi_disconnect_count();
/** Current modem power-save mode (0 = WIFI_PS_NONE), -1 on error. */
int rover_wifi_ps_mode();
/** bit0 = 802.11k rm, bit1 = 802.11v btm as currently configured. */
int rover_wifi_rm_btm_bits();
