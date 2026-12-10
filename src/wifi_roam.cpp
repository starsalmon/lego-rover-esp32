#include "wifi_roam.h"

#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <string.h>

#if __has_include("esp_idf_version.h")
#include "esp_idf_version.h"
#endif

namespace {

const char* g_ssid = "";
const char* g_pass = "";
uint32_t g_roam_count = 0;
uint32_t g_last_check_ms = 0;
uint32_t g_last_roam_ms = 0;
bool g_roam_suppress = false;
float g_rssi_avg = 0;          // EMA of WiFi.RSSI(), sampled every 1 s while up
uint32_t g_rssi_sample_ms = 0;
uint8_t g_prefer = 0;          // debug: BSSID last octet to roam to on the next scan (0 = none)
bool g_scan_prefer = false;
bool g_prefer_roam_now = false;
uint32_t g_check_ms = ROVER_WIFI_ROAM_CHECK_MS;   // grows after fruitless scans
volatile uint32_t g_scan_done = 0;
uint32_t g_app_scans = 0;
volatile uint32_t g_sta_disc = 0;
bool g_evt_hooked = false;

enum class ScanPhase : uint8_t { kIdle, kRunning };
ScanPhase g_scan = ScanPhase::kIdle;
bool g_scan_quality = false;   // running app scan was started by the link-quality trigger
uint32_t g_scan_end_ms = 0;    // last app scan finished (its off-channel time costs pings)

// ---- link-quality roaming state ----
uint32_t g_up_ms = 0;          // GOT_IP time on the current AP (dwell)
uint32_t g_bad_ts[16] = {0};   // ring of recent bad link-health samples (0 = empty)
uint8_t g_bad_i = 0;
uint32_t g_last_qscan_ms = 0;
uint32_t g_qscan_ms = ROVER_WIFI_QSCAN_MIN_MS;   // grows when no acceptable AP is found
uint32_t g_qroam_count = 0;
uint32_t g_qscan_count = 0;
char g_last_why = '-';         // R = RSSI roam, Q = link-quality roam, P = debug prefer
uint8_t g_last_from = 0, g_last_to = 0;
uint32_t g_last_roam_evt_ms = 0;
struct BadAp { uint8_t b[6]; uint32_t until_ms; };
BadAp g_bad_ap[4] = {};        // APs we left for bad link quality: soft RSSI penalty for a few minutes
int g_scan_rssi_before = 0;
// Last app scan, for decisions and diag: same-SSID APs seen, the current BSSID's RSSI measured by that scan
// (live, unlike the association record WiFi.RSSI() reads, which froze at -65 after a re-join in run l/m),
// strongest other same-SSID BSSID, and the outcome.
int g_ls_n = -1, g_ls_cur = -127, g_ls_best_rssi = -127;
uint8_t g_ls_best_oct = 0;
char g_ls_res = '-';           // R roamed, N no AP qualified, E scan empty/failed, P prefer, '-' none yet
uint32_t g_ls_ms = 0;
// Arduino's scanComplete() returns WIFI_SCAN_FAILED once max_ms_per_chan*20 (2.2 s here) has passed since the
// start, but a scan with the radio associated and busy (home-channel returns, traffic) often needs longer; the
// SCAN_DONE event and the results arrive afterwards. Treating that early -2 as a failure discarded every roam
// scan (run m: 277 scans, 0 roams, no candidate ever evaluated). Wait for our own SCAN_DONE event instead.
uint32_t g_scan_t0 = 0;
uint32_t g_scan_done_at = 0;
uint32_t g_scan_late = 0;      // scans whose results arrived after Arduino's own 2.2 s timeout
#ifndef ROVER_WIFI_SCAN_WAIT_MS
#define ROVER_WIFI_SCAN_WAIT_MS 8000U
#endif
void scan_wait_begin(uint32_t now) { g_scan_t0 = now | 1; g_scan_done_at = g_scan_done; }
// 0 = still running, 1 = SCAN_DONE seen (results readable), -1 = gave up waiting
int scan_wait_state(uint32_t now) {
  if (g_scan_done != g_scan_done_at) return 1;
  if ((now - g_scan_t0) > ROVER_WIFI_SCAN_WAIT_MS) return -1;
  return 0;
}

// Stale association RSSI: WiFi.RSSI() unchanged for this many 1 s samples while the link is bad =>
// force a fresh scan+join (the link manager then picks the strongest BSSID).
int g_rssi_last = 0;
uint32_t g_rssi_same_n = 0;
uint32_t g_stale_rejoins = 0;
uint32_t g_stale_rejoin_ms = 0;
#ifndef ROVER_WIFI_RSSI_STALE_S
#define ROVER_WIFI_RSSI_STALE_S 120U
#endif
#ifndef ROVER_WIFI_STALE_REJOIN_MIN_MS
#define ROVER_WIFI_STALE_REJOIN_MIN_MS 300000U
#endif
uint8_t g_scan_bssid_before[6] = {0};

void copy_current_bssid(uint8_t out[6]) {
  const uint8_t* b = WiFi.BSSID();
  if (b) {
    memcpy(out, b, 6);
  } else {
    memset(out, 0, 6);
  }
}

bool bssid_same(const uint8_t* a, const uint8_t* b) {
  return memcmp(a, b, 6) == 0;
}

void log_bssid(const char* tag, const uint8_t b[6]) {
  Serial.printf("%s %02X:%02X:%02X:%02X:%02X:%02X\n", tag, b[0], b[1], b[2], b[3], b[4],
                b[5]);
}

void apply_assisted_roaming() {
  wifi_config_t cfg{};
  if (esp_wifi_get_config(WIFI_IF_STA, &cfg) != ESP_OK) {
    return;
  }
  cfg.sta.rm_enabled = 1;
  cfg.sta.btm_enabled = 1;
#if defined(ESP_IDF_VERSION_MAJOR) && \
    (ESP_IDF_VERSION_MAJOR > 5 || \
     (ESP_IDF_VERSION_MAJOR == 5 && ESP_IDF_VERSION_MINOR >= 2))
  cfg.sta.ft_enabled = 1;
#endif
  if (esp_wifi_set_config(WIFI_IF_STA, &cfg) == ESP_OK) {
    Serial.println("[wifi] 802.11k/v assisted roaming enabled (rm+btm)");
  }
}

// ---------------- STA link manager (see wifi_roam.h) ----------------
enum class Link : uint8_t { kJoining, kUp, kBackoff, kScanning };
Link g_link = Link::kJoining;
uint32_t g_link_t0 = 0;          // join start / scan start
uint32_t g_link_next_ms = 0;     // backoff deadline
uint32_t g_link_attempts = 0;
uint32_t g_link_epoch = 0;
bool g_link_had = false;
bool g_link_tgt_set = false;
uint8_t g_link_tgt[6] = {0};
uint32_t g_link_join_ms = 12000;
portMUX_TYPE g_evt_mux = portMUX_INITIALIZER_UNLOCKED;
volatile bool g_evt_disc = false;
volatile bool g_evt_ip = false;
volatile uint8_t g_evt_reason = 0;
uint8_t g_evt_bssid[6] = {0};
uint8_t g_last_reason = 0;
bool g_good_set = false;          // last BSSID/channel we had an IP on: first re-join goes straight there
uint8_t g_good_bssid[6] = {0};
int32_t g_good_ch = 0;

struct Blocked { uint8_t b[6]; uint32_t until_ms; };
Blocked g_blocked[6] = {};

bool reason_is_own_leave(uint8_t r) {
  // 3 AUTH_LEAVE / 8 ASSOC_LEAVE: we left (WiFi.disconnect, roam, test drop); 207 ROAMING.
  return r == WIFI_REASON_AUTH_LEAVE || r == WIFI_REASON_ASSOC_LEAVE || r == 207;
}

bool is_blocked(const uint8_t* b, uint32_t now) {
  for (auto& e : g_blocked) {
    if (e.until_ms && (int32_t)(e.until_ms - now) > 0 && bssid_same(e.b, b)) return true;
  }
  return false;
}

void block_bssid(const uint8_t* b, uint32_t now, uint32_t ms) {
  static const uint8_t zero[6] = {0};
  if (!b || bssid_same(b, zero)) return;
  Blocked* slot = &g_blocked[0];
  for (auto& e : g_blocked) {
    if (bssid_same(e.b, b)) { slot = &e; break; }
    if (!e.until_ms || (int32_t)(e.until_ms - now) <= 0) slot = &e;
  }
  memcpy(slot->b, b, 6);
  slot->until_ms = (now + ms) | 1;
  Serial.printf("[wifi] block %02X:%02X:%02X:%02X:%02X:%02X for %lus\n", b[0], b[1], b[2], b[3], b[4],
                b[5], (unsigned long)(ms / 1000));
}

bool ap_penalised(const uint8_t* b, uint32_t now) {
  if (!b) return false;
  for (auto& e : g_bad_ap) {
    if (e.until_ms && (int32_t)(e.until_ms - now) > 0 && bssid_same(e.b, b)) return true;
  }
  return false;
}

int ap_penalty(const uint8_t* b, uint32_t now) {
  return ap_penalised(b, now) ? ROVER_WIFI_BAD_AP_PENALTY_DB : 0;
}

void penalise_ap(const uint8_t* b, uint32_t now) {
  static const uint8_t zero[6] = {0};
  if (!b || bssid_same(b, zero)) return;
  BadAp* slot = &g_bad_ap[0];
  uint32_t oldest = 0xFFFFFFFFu;
  for (auto& e : g_bad_ap) {
    if (bssid_same(e.b, b)) { slot = &e; break; }
    if (!e.until_ms || (int32_t)(e.until_ms - now) <= 0) { slot = &e; oldest = 0; continue; }
    if (oldest && e.until_ms < oldest) { oldest = e.until_ms; slot = &e; }
  }
  memcpy(slot->b, b, 6);
  slot->until_ms = (now + ROVER_WIFI_BAD_AP_MS) | 1;
  Serial.printf("[wifi] bad link on %02X: -%d dB penalty for %lus\n", b[5], ROVER_WIFI_BAD_AP_PENALTY_DB,
                (unsigned long)(ROVER_WIFI_BAD_AP_MS / 1000));
}

int bad_recent(uint32_t now) {
  int c = 0;
  for (uint32_t t : g_bad_ts) {
    if (t && (now - t) < ROVER_WIFI_QBAD_WINDOW_MS) c++;
  }
  return c;
}

void bad_clear() {
  memset(g_bad_ts, 0, sizeof(g_bad_ts));
}

// Link-health samples are only evidence about the AP while associated and settled: not during an
// app scan (off-channel by design), not right after it, and not in the first seconds after a join.
bool quality_sample_valid(uint32_t now) {
  if (g_link != Link::kUp || WiFi.status() != WL_CONNECTED) return false;
  if (g_scan == ScanPhase::kRunning) return false;
  if (g_scan_end_ms && (now - g_scan_end_ms) < 4000U) return false;
  if (g_up_ms && (now - g_up_ms) < 5000U) return false;
  return true;
}

void note_bad(uint32_t now) {
  g_bad_ts[g_bad_i] = now | 1;
  g_bad_i = (uint8_t)((g_bad_i + 1) % (sizeof(g_bad_ts) / sizeof(g_bad_ts[0])));
}

void note_roam(char why, const uint8_t* from, const uint8_t* to, uint32_t now) {
  g_last_why = why;
  g_last_from = from ? from[5] : 0;
  g_last_to = to ? to[5] : 0;
  g_last_roam_evt_ms = now | 1;
}

uint32_t backoff_ms(uint32_t attempt) {
  uint32_t d = 300U << (attempt > 5 ? 5 : attempt);   // 0.3, 0.6, 1.2, 2.4, 4.8, 9.6 s
  if (d > 8000U) d = 8000U;
  return d + (uint32_t)random(0, 250);
}

void link_join(const uint8_t* bssid, int32_t ch, uint32_t now) {
  g_link_attempts++;
  if (bssid) {
    memcpy(g_link_tgt, bssid, 6);
    g_link_tgt_set = true;
    Serial.printf("[wifi] join #%lu ch%ld ", (unsigned long)g_link_attempts, (long)ch);
    log_bssid("bssid", g_link_tgt);
    WiFi.begin(g_ssid, g_pass, ch, g_link_tgt);
  } else {
    g_link_tgt_set = false;
    Serial.printf("[wifi] join #%lu any BSSID\n", (unsigned long)g_link_attempts);
    WiFi.begin(g_ssid, g_pass);
  }
  g_link = Link::kJoining;
  g_link_t0 = now;
}

void link_to_backoff(uint32_t now) {
  g_link = Link::kBackoff;
  g_link_next_ms = now + backoff_ms(g_link_attempts);
}

void link_pick_and_join(int n, uint32_t now) {
  int best = -1, best_rssi = -127, any = -1, any_rssi = -127;
  for (int i = 0; i < n; i++) {
    if (WiFi.SSID(i) != g_ssid) continue;
    const uint8_t* b = WiFi.BSSID(i);
    const int r = WiFi.RSSI(i);
    if (!b) continue;
    if (r > any_rssi) { any_rssi = r; any = i; }
    const int eff = r - ap_penalty(b, now);   // recently-bad AP: soft penalty, still usable
    if (!is_blocked(b, now) && eff > best_rssi) { best_rssi = eff; best = i; }
  }
  const int pick = best >= 0 ? best : any;   // all blocked -> strongest anyway (never stop)
  if (pick < 0) {
    WiFi.scanDelete();
    link_join(nullptr, 0, now);   // SSID not seen: let the driver search all channels
    return;
  }
  uint8_t b[6];
  memcpy(b, WiFi.BSSID(pick), 6);
  const int32_t ch = WiFi.channel(pick);
  Serial.printf("[wifi] scan: %d APs, pick rssi %d%s\n", n, WiFi.RSSI(pick), best < 0 ? " (all blocked)" : "");
  WiFi.scanDelete();
  link_join(b, ch, now);
}

void link_events(uint32_t now) {
  bool disc = false, ip = false;
  uint8_t reason = 0, bssid[6];
  portENTER_CRITICAL(&g_evt_mux);
  disc = g_evt_disc; ip = g_evt_ip; reason = g_evt_reason; memcpy(bssid, g_evt_bssid, 6);
  g_evt_disc = false; g_evt_ip = false;
  portEXIT_CRITICAL(&g_evt_mux);
  if (disc) {
    g_last_reason = reason;
    const bool stale = g_link == Link::kJoining && g_link_tgt_set && !bssid_same(bssid, g_link_tgt) &&
                       reason_is_own_leave(reason);   // leaving the old AP while joining a new one
    if (!stale && (g_link == Link::kUp || g_link == Link::kJoining)) {
      Serial.printf("[wifi] disconnected reason=%u ", (unsigned)reason);
      log_bssid("bssid", bssid);
      if (!reason_is_own_leave(reason)) block_bssid(bssid, now, 60000);
      g_scan = ScanPhase::kIdle;
      link_to_backoff(now);
    }
  }
  if (ip && WiFi.status() == WL_CONNECTED) {
    if (g_link_had) {
      g_link_epoch++;
      Serial.printf("[wifi] re-joined after %lu attempts (epoch %lu) rssi %d\n",
                    (unsigned long)g_link_attempts, (unsigned long)g_link_epoch, WiFi.RSSI());
    }
    g_link_had = true;
    g_link = Link::kUp;
    g_up_ms = now;
    bad_clear();
    if (const uint8_t* b = WiFi.BSSID()) {
      Serial.printf("[wifi] up on %02X ch%d rssi %d\n", b[5], (int)WiFi.channel(), WiFi.RSSI());
    }
    g_rssi_avg = 0;
    g_check_ms = ROVER_WIFI_ROAM_CHECK_MS;
    g_last_check_ms = now;   // let the EMA settle before the first roam check
    if (const uint8_t* b = WiFi.BSSID()) {
      memcpy(g_good_bssid, b, 6);
      g_good_ch = WiFi.channel();
      g_good_set = true;
    }
    g_link_attempts = 0;
    g_link_join_ms = 12000;
    WiFi.setSleep(WIFI_PS_NONE);
  }
}

void link_tick(uint32_t now) {
  link_events(now);
  switch (g_link) {
    case Link::kUp: {
      static uint32_t down_seen = 0;   // safety net if a DISCONNECTED event was missed
      if (WiFi.status() == WL_CONNECTED) { down_seen = 0; break; }
      if (!down_seen) { down_seen = now | 1; break; }
      if (now - down_seen > 3000) {
        down_seen = 0;
        Serial.println("[wifi] link down without event");
        link_to_backoff(now);
      }
      break;
    }
    case Link::kJoining:
      if (WiFi.status() == WL_CONNECTED && (uint32_t)WiFi.localIP() != 0) {
        portENTER_CRITICAL(&g_evt_mux); g_evt_ip = true; portEXIT_CRITICAL(&g_evt_mux);   // missed GOT_IP
        break;
      }
      if (now - g_link_t0 > g_link_join_ms) {
        Serial.printf("[wifi] join timeout (%lus)\n", (unsigned long)(g_link_join_ms / 1000));
        if (g_link_tgt_set) block_bssid(g_link_tgt, now, 30000);
        WiFi.disconnect(false);
        link_to_backoff(now);
      }
      break;
    case Link::kBackoff:
      if ((int32_t)(now - g_link_next_ms) < 0) break;
      WiFi.disconnect(false);
      // Fast path (ESP-IDF "fast connect"): first try after a loss goes straight to the AP we just had,
      // no scan, unless it is the one that refused/dropped us. Later tries scan for the best other BSSID.
      if (g_link_attempts == 0 && g_good_set && !is_blocked(g_good_bssid, now) &&
          !ap_penalised(g_good_bssid, now)) {
        link_join(g_good_bssid, g_good_ch, now);
        g_link_join_ms = 6000;
        break;
      }
      g_link_join_ms = 12000;
      g_app_scans++;
      if (WiFi.scanNetworks(true, false) == -1) {
        g_link = Link::kScanning;
        g_link_t0 = now;
        scan_wait_begin(now);
      } else {
        link_join(nullptr, 0, now);
      }
      break;
    case Link::kScanning: {
      const int w = scan_wait_state(now);
      if (w == 0) break;
      if (w < 0) { WiFi.scanDelete(); link_join(nullptr, 0, now); break; }
      const int n = WiFi.scanComplete();
      if (n < 0) { link_join(nullptr, 0, now); break; }
      link_pick_and_join(n, now);
      break;
    }
  }
}

void record_scan(int n, const uint8_t cur[6], uint32_t now_ms) {
  g_ls_ms = now_ms | 1;
  g_ls_n = 0; g_ls_cur = -127; g_ls_best_rssi = -127; g_ls_best_oct = 0;
  for (int i = 0; i < n; i++) {
    if (WiFi.SSID(i) != g_ssid) continue;
    const uint8_t* b = WiFi.BSSID(i);
    if (!b) continue;
    g_ls_n++;
    const int r = WiFi.RSSI(i);
    if (bssid_same(b, cur)) {
      if (r > g_ls_cur) g_ls_cur = r;
    } else if (r > g_ls_best_rssi) {
      g_ls_best_rssi = r; g_ls_best_oct = b[5];
    }
  }
  Serial.printf("[wifi] scan: %d same-SSID APs, current %02X %d dBm (assoc %d), best other %02X %d dBm\n", g_ls_n, cur[5],
                g_ls_cur, WiFi.RSSI(), g_ls_best_oct, g_ls_best_rssi);
}

// Current AP RSSI for roam decisions: the value the same scan measured (apples to apples with the
// candidates); the association record only when the scan did not see the current BSSID.
int current_rssi_for_roam(int fallback) {
  return g_ls_cur > -127 ? g_ls_cur : fallback;
}

void finish_scan_and_maybe_roam(uint32_t now_ms) {
  const int n = WiFi.scanComplete();
  g_scan = ScanPhase::kIdle;
  g_scan_end_ms = now_ms | 1;
  const bool quality = g_scan_quality;
  g_scan_quality = false;
  if (n <= 0) {
    g_ls_ms = now_ms | 1; g_ls_n = n; g_ls_res = 'E';
    if (n >= 0) {
      WiFi.scanDelete();
    }
    if (quality) g_qscan_ms = g_qscan_ms * 2 > ROVER_WIFI_QSCAN_MAX_MS ? ROVER_WIFI_QSCAN_MAX_MS : g_qscan_ms * 2;
    return;
  }

  record_scan(n, g_scan_bssid_before, now_ms);
  g_ls_res = 'N';
  int best_idx = -1;
  int best_rssi = -127;
  if (g_scan_prefer) {   // debug prefer: take the requested BSSID if seen, whatever its RSSI
    g_scan_prefer = false;
    const uint8_t want = g_prefer;
    g_prefer = 0;
    for (int i = 0; i < n; i++) {
      const uint8_t* cand = WiFi.BSSID(i);
      if (WiFi.SSID(i) == g_ssid && cand && cand[5] == want && WiFi.RSSI(i) > best_rssi) {
        best_rssi = WiFi.RSSI(i);
        best_idx = i;
      }
    }
    if (best_idx < 0 || bssid_same(WiFi.BSSID(best_idx), g_scan_bssid_before)) {
      Serial.printf("[wifi] prefer %02X: %s\n", want, best_idx < 0 ? "not seen" : "already on it");
      WiFi.scanDelete();
      return;
    }
    g_prefer_roam_now = true;
  } else if (quality) {
  // Link-quality roam: the current AP has been dropping/stalling traffic. Move to another AP that is
  // within ROVER_WIFI_QROAM_WITHIN_DB of the current one or stronger (after its bad-AP penalty).
  const int current_rssi = current_rssi_for_roam(WiFi.RSSI() < 0 ? WiFi.RSSI() : (int)lroundf(g_rssi_avg));
  int best_eff = -127;
  for (int i = 0; i < n; i++) {
    if (WiFi.SSID(i) != g_ssid) continue;
    const uint8_t* cand = WiFi.BSSID(i);
    if (!cand || bssid_same(cand, g_scan_bssid_before) || is_blocked(cand, now_ms)) continue;
    const int eff = WiFi.RSSI(i) - ap_penalty(cand, now_ms);
    if (eff >= current_rssi - ROVER_WIFI_QROAM_WITHIN_DB && eff > best_eff) {
      best_eff = eff;
      best_rssi = WiFi.RSSI(i);
      best_idx = i;
    }
  }
  if (best_idx < 0) {
    Serial.printf("[wifi] link-quality scan: no AP within %d dB of current %d\n", ROVER_WIFI_QROAM_WITHIN_DB,
                  current_rssi);
    WiFi.scanDelete();
    g_qscan_ms = g_qscan_ms * 2 > ROVER_WIFI_QSCAN_MAX_MS ? ROVER_WIFI_QSCAN_MAX_MS : g_qscan_ms * 2;
    return;
  }
  } else {
  // Roam only when the current AP is weak (smoothed < trigger) and another is clearly better:
  // >= HYSTERESIS dB above the smoothed current RSSI, not blocked. Plus MIN_INTERVAL between roams: no flapping.
  const int current_rssi = current_rssi_for_roam((int)lroundf(g_rssi_avg));

  for (int i = 0; i < n; i++) {
    if (WiFi.SSID(i) != g_ssid) {
      continue;
    }
    const uint8_t* cand = WiFi.BSSID(i);
    if (cand && bssid_same(cand, g_scan_bssid_before)) {
      continue;
    }
    if (cand && is_blocked(cand, now_ms)) {
      continue;
    }
    const int rssi = WiFi.RSSI(i);
    const int eff = rssi - ap_penalty(cand, now_ms);   // a recently-bad AP needs an extra margin
    if (eff >= current_rssi + ROVER_WIFI_ROAM_HYSTERESIS_DB &&
        rssi > best_rssi) {
      best_rssi = rssi;
      best_idx = i;
    }
  }
  }
  if (best_idx < 0) {
    WiFi.scanDelete();
    g_check_ms = g_check_ms * 2 > ROVER_WIFI_ROAM_MAX_CHECK_MS ? ROVER_WIFI_ROAM_MAX_CHECK_MS : g_check_ms * 2;
    return;
  }
  if (!quality && best_rssi != -127 && g_last_roam_ms &&
      (now_ms - g_last_roam_ms) < ROVER_WIFI_ROAM_MIN_INTERVAL_MS && !g_prefer_roam_now) {
    WiFi.scanDelete();
    return;
  }
  const char why = g_prefer_roam_now ? 'P' : (quality ? 'Q' : 'R');
  g_ls_res = why == 'P' ? 'P' : 'R';
  g_prefer_roam_now = false;
  g_check_ms = ROVER_WIFI_ROAM_CHECK_MS;

  const uint8_t* tgt = WiFi.BSSID(best_idx);
  const int32_t ch = WiFi.channel(best_idx);
  if (!tgt || ch <= 0) {
    WiFi.scanDelete();
    return;
  }
  uint8_t tgt_bssid[6];
  memcpy(tgt_bssid, tgt, 6);

  Serial.printf("[wifi] roam #%lu (%s): rssi %d -> %d ch%ld bad=%d ",
                (unsigned long)(g_roam_count + 1), why == 'Q' ? "link quality" : (why == 'P' ? "prefer" : "rssi"),
                g_scan_rssi_before, best_rssi, (long)ch, bad_recent(now_ms));
  log_bssid("from", g_scan_bssid_before);
  log_bssid("to", tgt_bssid);

  if (why == 'Q') {
    penalise_ap(g_scan_bssid_before, now_ms);   // don't flap straight back to the AP that was bad
    g_qroam_count++;
    g_qscan_ms = ROVER_WIFI_QSCAN_MIN_MS;
  }
  note_roam(why, g_scan_bssid_before, tgt_bssid, now_ms);
  g_roam_count++;
  g_last_roam_ms = now_ms;
  WiFi.scanDelete();
  WiFi.disconnect(false);
  link_join(tgt_bssid, ch, now_ms);
}

}  // namespace

void rover_wifi_sta_common_setup(int tx_power_wifi_enum) {
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
  WiFi.persistent(false);        // no NVS write per WiFi.begin()
  WiFi.setAutoReconnect(false);  // the link manager owns reconnects (see wifi_roam.h)
  WiFi.setSleep(WIFI_PS_NONE);
  esp_wifi_set_ps(WIFI_PS_NONE);
  if (tx_power_wifi_enum != 0) {
    WiFi.setTxPower((wifi_power_t)tx_power_wifi_enum);
  }
  apply_assisted_roaming();
  if (!g_evt_hooked) {
    g_evt_hooked = true;
    WiFi.onEvent([](arduino_event_id_t, arduino_event_info_t) { g_scan_done++; },
                 ARDUINO_EVENT_WIFI_SCAN_DONE);
    WiFi.onEvent(
        [](arduino_event_id_t, arduino_event_info_t info) {
          g_sta_disc++;
          portENTER_CRITICAL(&g_evt_mux);
          g_evt_disc = true;
          g_evt_reason = info.wifi_sta_disconnected.reason;
          memcpy(g_evt_bssid, info.wifi_sta_disconnected.bssid, 6);
          portEXIT_CRITICAL(&g_evt_mux);
        },
        ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
    WiFi.onEvent(
        [](arduino_event_id_t, arduino_event_info_t) {
          portENTER_CRITICAL(&g_evt_mux);
          g_evt_ip = true;
          portEXIT_CRITICAL(&g_evt_mux);
        },
        ARDUINO_EVENT_WIFI_STA_GOT_IP);
  }
}

void rover_wifi_roam_init(const char* ssid, const char* pass) {
  g_ssid = ssid ? ssid : "";
  g_pass = pass ? pass : "";
  g_last_check_ms = millis();
}

void rover_wifi_roam_set_suppress(bool suppress) { g_roam_suppress = suppress; }

void rover_wifi_roam_tick(uint32_t now_ms) {
  if (!g_ssid[0]) {
    return;
  }
  link_tick(now_ms);
  if (g_link != Link::kUp || g_roam_suppress) {
    return;
  }

  if (g_scan == ScanPhase::kRunning) {
    const int w = scan_wait_state(now_ms);
    if (w == 0) {
      return;
    }
    if (w < 0) {   // no SCAN_DONE in time: give up on this scan (backs off like an empty scan)
      g_ls_ms = now_ms | 1; g_ls_n = -2; g_ls_res = 'T';
      g_scan_prefer = false; g_prefer = 0; g_prefer_roam_now = false;
      if (g_scan_quality) g_qscan_ms = g_qscan_ms * 2 > ROVER_WIFI_QSCAN_MAX_MS ? ROVER_WIFI_QSCAN_MAX_MS : g_qscan_ms * 2;
      WiFi.scanDelete();
      g_scan = ScanPhase::kIdle;
      g_scan_quality = false;
      g_scan_end_ms = now_ms | 1;
      return;
    }
    if (WiFi.scanComplete() >= 0 && (now_ms - g_scan_t0) > 2200U) g_scan_late++;
    finish_scan_and_maybe_roam(now_ms);
    return;
  }

  if (WiFi.status() != WL_CONNECTED) {
    return;
  }
  if (g_prefer && !g_scan_prefer) {
    g_scan_prefer = true;
    g_scan_rssi_before = WiFi.RSSI();
    copy_current_bssid(g_scan_bssid_before);
    g_app_scans++;
    const int rc = WiFi.scanNetworks(true, false, false, ROVER_WIFI_ROAM_SCAN_MS_PER_CH);
    if (rc == -1) {
      scan_wait_begin(now_ms);
      g_scan = ScanPhase::kRunning;
    } else {
      finish_scan_and_maybe_roam(now_ms);
    }
    return;
  }
  if (now_ms - g_rssi_sample_ms >= 1000U) {
    g_rssi_sample_ms = now_ms;
    const int r = WiFi.RSSI();
    if (r < 0) g_rssi_avg = (g_rssi_avg == 0) ? (float)r : g_rssi_avg * 0.8f + (float)r * 0.2f;   // ~5 s EMA
    if (r == g_rssi_last) g_rssi_same_n++; else { g_rssi_same_n = 0; g_rssi_last = r; }
  }
  // Frozen association RSSI on a bad link: the radio's view of this AP is stale. Drop it and let the link
  // manager scan and join the strongest BSSID (skipping its fast path back to this one).
  if (g_rssi_same_n >= ROVER_WIFI_RSSI_STALE_S && bad_recent(now_ms) >= ROVER_WIFI_QBAD_N &&
      (!g_stale_rejoin_ms || (now_ms - g_stale_rejoin_ms) >= ROVER_WIFI_STALE_REJOIN_MIN_MS)) {
    g_stale_rejoin_ms = now_ms | 1;
    g_stale_rejoins++;
    Serial.printf("[wifi] RSSI stuck at %d for %lus on a bad link: re-joining via scan\n", g_rssi_last,
                  (unsigned long)g_rssi_same_n);
    g_rssi_same_n = 0;
    g_good_set = false;
    WiFi.disconnect(false);
    return;
  }
  // Link-quality trigger: enough bad health samples in the window, after the minimum dwell on this AP,
  // rate-limited (backs off when no acceptable AP is found). Healthy links never scan here.
  if (bad_recent(now_ms) >= ROVER_WIFI_QBAD_N && (now_ms - g_up_ms) >= ROVER_WIFI_QROAM_DWELL_MS &&
      (!g_last_roam_ms || (now_ms - g_last_roam_ms) >= ROVER_WIFI_QROAM_DWELL_MS) &&
      (!g_last_qscan_ms || (now_ms - g_last_qscan_ms) >= g_qscan_ms)) {
    g_last_qscan_ms = now_ms;
    g_qscan_count++;
    g_scan_quality = true;
    g_scan_rssi_before = WiFi.RSSI();
    copy_current_bssid(g_scan_bssid_before);
    Serial.printf("[wifi] link-quality scan #%lu: %d bad samples in %lus on %02X rssi %d\n",
                  (unsigned long)g_qscan_count, bad_recent(now_ms),
                  (unsigned long)(ROVER_WIFI_QBAD_WINDOW_MS / 1000), g_scan_bssid_before[5], g_scan_rssi_before);
    g_app_scans++;
    const int rc = WiFi.scanNetworks(true, false, false, ROVER_WIFI_ROAM_SCAN_MS_PER_CH);
    if (rc == -1) {
      scan_wait_begin(now_ms);
      g_scan = ScanPhase::kRunning;
    } else if (rc >= 0) {
      finish_scan_and_maybe_roam(now_ms);
    } else {
      g_scan_quality = false;
    }
    return;
  }
  if (g_last_check_ms && (now_ms - g_last_check_ms) < g_check_ms) {
    return;
  }
  g_last_check_ms = now_ms;

  const int rssi = (int)lroundf(g_rssi_avg);
  if (g_rssi_avg == 0 || rssi >= ROVER_WIFI_ROAM_RSSI_TRIGGER_DBM) {
    g_check_ms = ROVER_WIFI_ROAM_CHECK_MS;   // healthy again: next weak spell scans promptly
    return;
  }

  g_scan_rssi_before = rssi;
  copy_current_bssid(g_scan_bssid_before);
  g_app_scans++;
  g_scan_quality = false;
  const int rc = WiFi.scanNetworks(true, false, false, ROVER_WIFI_ROAM_SCAN_MS_PER_CH);
  if (rc == -1) {
    scan_wait_begin(now_ms);
    g_scan = ScanPhase::kRunning;
  } else if (rc >= 0) {
    finish_scan_and_maybe_roam(now_ms);
  }
}

uint32_t rover_wifi_roam_count() { return g_roam_count; }
int rover_wifi_roam_rssi_avg() { return (int)lroundf(g_rssi_avg); }
bool rover_wifi_roam_prefer(uint8_t last_octet) {
  if (g_scan == ScanPhase::kRunning || g_prefer) return false;
  g_prefer = last_octet;
  return true;
}

uint8_t rover_wifi_bssid_last_octet() {
  const uint8_t* b = WiFi.BSSID();
  return b ? b[5] : 0;
}

uint32_t rover_wifi_scan_done_count() { return g_scan_done; }
uint32_t rover_wifi_app_scan_count() { return g_app_scans; }
uint32_t rover_wifi_disconnect_count() { return g_sta_disc; }

int rover_wifi_ps_mode() {
  wifi_ps_type_t ps = WIFI_PS_NONE;
  if (esp_wifi_get_ps(&ps) != ESP_OK) {
    return -1;
  }
  return (int)ps;
}

int rover_wifi_rm_btm_bits() {
  wifi_config_t cfg{};
  if (esp_wifi_get_config(WIFI_IF_STA, &cfg) != ESP_OK) {
    return -1;
  }
  return (cfg.sta.rm_enabled ? 1 : 0) | (cfg.sta.btm_enabled ? 2 : 0);
}

void rover_wifi_link_begin() {
  g_link_join_ms = 20000;   // first join after boot may be slow
  link_join(nullptr, 0, millis());
}
bool rover_wifi_link_up() { return g_link == Link::kUp; }
uint32_t rover_wifi_link_epoch() { return g_link_epoch; }
uint8_t rover_wifi_link_last_reason() { return g_last_reason; }
uint32_t rover_wifi_link_attempts() { return g_link_attempts; }
void rover_wifi_link_test_drop() {
  Serial.println("[wifi] test drop requested");
  WiFi.disconnect(false);   // ASSOC_LEAVE: not blocked, manager re-joins after backoff
}

void rover_wifi_link_quality(bool good) {
  const uint32_t now = millis();
  if (good || !quality_sample_valid(now)) return;
  note_bad(now);
}
void rover_wifi_link_gap(uint32_t gap_ms) {
  if (gap_ms < ROVER_WIFI_QGAP_MS) return;
  const uint32_t now = millis();
  if (!quality_sample_valid(now)) return;
  note_bad(now);
}
int rover_wifi_link_bad_samples() { return bad_recent(millis()); }
uint32_t rover_wifi_qroam_count() { return g_qroam_count; }
int rover_wifi_last_scan_n() { return g_ls_n; }
int rover_wifi_last_scan_cur_rssi() { return g_ls_cur; }
uint8_t rover_wifi_last_scan_best_octet() { return g_ls_best_oct; }
int rover_wifi_last_scan_best_rssi() { return g_ls_best_rssi; }
char rover_wifi_last_scan_result() { return g_ls_res; }
int32_t rover_wifi_last_scan_age_s() { return g_ls_ms ? (int32_t)((millis() - g_ls_ms) / 1000U) : -1; }
uint32_t rover_wifi_rssi_same_s() { return g_rssi_same_n; }
uint32_t rover_wifi_stale_rejoins() { return g_stale_rejoins; }
uint32_t rover_wifi_scan_late_count() { return g_scan_late; }
uint32_t rover_wifi_qscan_count() { return g_qscan_count; }
char rover_wifi_last_roam_why() { return g_last_why; }
uint8_t rover_wifi_last_roam_from() { return g_last_from; }
uint8_t rover_wifi_last_roam_to() { return g_last_to; }
uint32_t rover_wifi_last_roam_age_s() {
  return g_last_roam_evt_ms ? (millis() - g_last_roam_evt_ms) / 1000U : 0xFFFFFFFFu;
}
