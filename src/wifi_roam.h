#pragma once

#include <stdint.h>

#ifndef ROVER_WIFI_ROAM_RSSI_TRIGGER_DBM
#define ROVER_WIFI_ROAM_RSSI_TRIGGER_DBM (-78)
#endif
#ifndef ROVER_WIFI_ROAM_HYSTERESIS_DB
#define ROVER_WIFI_ROAM_HYSTERESIS_DB (8)
#endif
#ifndef ROVER_WIFI_ROAM_CHECK_MS
#define ROVER_WIFI_ROAM_CHECK_MS (10000U)
#endif
#ifndef ROVER_WIFI_ROAM_MAX_CHECK_MS
#define ROVER_WIFI_ROAM_MAX_CHECK_MS (60000U)   // fruitless scans back off 10 -> 20 -> 40 -> 60 s (each scan stalls traffic)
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
/** Smoothed RSSI the roam policy uses (EMA, dBm). */
int rover_wifi_roam_rssi_avg();
/** Debug: scan once and roam to the same-SSID AP whose BSSID ends in last_octet (ignores hysteresis/interval).
 *  The normal roam policy applies again afterwards. Returns false if a scan is already running. */
bool rover_wifi_roam_prefer(uint8_t last_octet);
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

/* ---- STA link manager (2026-12-07) ----------------------------------------------------------
 * Owns association instead of Arduino's autoReconnect, which re-joins the same strongest BSSID and
 * gives up for good on some reasons (AUTH_FAIL), so an AP that refuses the board (UniFi AP lock) or a
 * BSSID that went out of range left the board offline until a power cycle. Pattern: the ESP-IDF
 * station example's event-driven reconnect, plus exponential backoff and a short BSSID blocklist:
 *   STA_DISCONNECTED (any reason) -> backoff (0.3 s * 2^n, cap 8 s, never gives up) -> async scan ->
 *   join the strongest same-SSID BSSID that has not just refused/dropped us -> GOT_IP = up.
 * Reasons where the AP refused or was lost (everything except our own leave/roam) block that BSSID
 * for 60 s; if every candidate is blocked the strongest is tried anyway. A join that has no IP in
 * 12 s counts as a failure. Each re-join after a loss bumps rover_wifi_link_epoch(): the micro-ROS
 * code tears its session down on a new epoch so the UDP transport and entities are rebuilt clean. */
/** Start the first association (replaces WiFi.begin / set_microros_wifi_transports' begin). */
void rover_wifi_link_begin();
/** True while associated with an IP. */
bool rover_wifi_link_up();
/** Bumps on every successful re-join after a link loss (not the first join). */
uint32_t rover_wifi_link_epoch();
/** Last STA_DISCONNECTED reason (wifi_err_reason_t), 0 if none. */
uint8_t rover_wifi_link_last_reason();
/** Join attempts since the link was last up (0 while up). */
uint32_t rover_wifi_link_attempts();
/** Diagnostic: drop the association now; the manager re-joins by itself. */
void rover_wifi_link_test_drop();
