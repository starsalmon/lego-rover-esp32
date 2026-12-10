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

// App roam scans visit all 13 channels; shorter per-channel dwell keeps the off-channel time ~1.5 s.
#ifndef ROVER_WIFI_ROAM_SCAN_MS_PER_CH
#define ROVER_WIFI_ROAM_SCAN_MS_PER_CH (110U)
#endif

/* ---- Link-quality roaming (2026-12-09) ------------------------------------------------------
 * RSSI alone missed the real failure: on one AP the boards stalled for seconds at -50 dBm while the
 * other AP was clean in the same rooms. Each board feeds the link-health signal it already has
 * (agent ping result, micro-ROS session loss, publish stalls >= 1 s, gateway ping on the cam) into
 * rover_wifi_link_quality()/rover_wifi_link_gap(). When QBAD_N bad samples land inside QBAD_WINDOW
 * (and the board has dwelt QROAM_DWELL on this AP), one app scan runs; if another AP is within
 * QROAM_WITHIN_DB of the current RSSI or stronger, the board roams there and the AP it left gets a
 * BAD_AP_PENALTY_DB soft penalty for BAD_AP_MS (all roam/join choices subtract it), so it does not
 * flap back. Fruitless quality scans back off QSCAN_MIN -> QSCAN_MAX. Samples taken during/just after
 * an app scan or a join are ignored. A healthy link never scans or drops. */
#ifndef ROVER_WIFI_QBAD_N
#define ROVER_WIFI_QBAD_N (4)
#endif
#ifndef ROVER_WIFI_QBAD_WINDOW_MS
#define ROVER_WIFI_QBAD_WINDOW_MS (15000U)
#endif
#ifndef ROVER_WIFI_QGAP_MS
#define ROVER_WIFI_QGAP_MS (1000U)
#endif
#ifndef ROVER_WIFI_QROAM_WITHIN_DB
#define ROVER_WIFI_QROAM_WITHIN_DB (5)
#endif
#ifndef ROVER_WIFI_QROAM_DWELL_MS
#define ROVER_WIFI_QROAM_DWELL_MS (60000U)
#endif
#ifndef ROVER_WIFI_QSCAN_MIN_MS
#define ROVER_WIFI_QSCAN_MIN_MS (30000U)
#endif
#ifndef ROVER_WIFI_QSCAN_MAX_MS
#define ROVER_WIFI_QSCAN_MAX_MS (120000U)
#endif
#ifndef ROVER_WIFI_BAD_AP_MS
#define ROVER_WIFI_BAD_AP_MS (300000U)
#endif
#ifndef ROVER_WIFI_BAD_AP_PENALTY_DB
#define ROVER_WIFI_BAD_AP_PENALTY_DB (10)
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

/** Link-health sample from the board's own check (agent ping, gateway ping): false = missed/late. */
void rover_wifi_link_quality(bool good);
/** Traffic stall of gap_ms (publish/session); >= ROVER_WIFI_QGAP_MS counts as one bad sample. */
void rover_wifi_link_gap(uint32_t gap_ms);
/** Bad samples inside the current window. */
int rover_wifi_link_bad_samples();
/** Link-quality roams done / link-quality scans started. */
uint32_t rover_wifi_qroam_count();
uint32_t rover_wifi_qscan_count();
/** Last app scan: same-SSID APs seen (-1 none yet, <=0 empty/failed), the current BSSID's RSSI measured by that scan
 *  (-127 = not seen), strongest other same-SSID BSSID last octet + RSSI, result ('R' roamed, 'N' none qualified,
 *  'E' empty, 'P' prefer), age in s (-1 = never). Roam decisions compare candidates against the scan-measured RSSI. */
int rover_wifi_last_scan_n();
int rover_wifi_last_scan_cur_rssi();
uint8_t rover_wifi_last_scan_best_octet();
int rover_wifi_last_scan_best_rssi();
char rover_wifi_last_scan_result();
int32_t rover_wifi_last_scan_age_s();
/** Seconds WiFi.RSSI() (association record) has returned the same value; a frozen value on a bad link forces a re-join. */
uint32_t rover_wifi_rssi_same_s();
uint32_t rover_wifi_stale_rejoins();
/** Scans whose results arrived after Arduino core own 2.2 s scanComplete() timeout (used to be discarded). */
uint32_t rover_wifi_scan_late_count();
/** Last roam: why ('R' rssi, 'Q' link quality, 'P' debug prefer, '-' none), BSSID last octets, age (s). */
char rover_wifi_last_roam_why();
uint8_t rover_wifi_last_roam_from();
uint8_t rover_wifi_last_roam_to();
uint32_t rover_wifi_last_roam_age_s();
