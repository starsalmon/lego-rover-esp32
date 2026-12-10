// Command lease: how long a received /cmd_vel may keep the drive moving.
//
// The drive board stamps a command with its *arrival* time, so a command that sat
// in the Wi-Fi/agent path for a second arrives looking fresh, and the zero that
// followed it can be lost (best-effort). A plain 400 ms deadman then keeps spinning
// on stale data. The lease limits how much drive time arrivals can buy: each
// arrival earns at most twice the time since the previous one (capped), so a stalled
// link that delivers old commands in a burst, or one at a time after a gap, earns
// (almost) nothing, while a steady stream keeps the full 400 ms window.
//
//   steady 20 Hz  -> lease sits at the 400 ms cap (same as the old deadman)
//   steady 5 Hz   -> still at the cap
//   burst of N stale commands within a few ms -> a few ms of lease
//   first command after a stall (> kStallMs since the previous) -> no lease; the
//   stream must resume at cadence before the drive moves again
#pragma once
#include <stdint.h>

class RoverCmdLease {
 public:
  static constexpr uint32_t kMaxMs = 400;
  static constexpr uint32_t kStallMs = 250;
  static constexpr uint32_t kStepCapMs = 200;

  // Returns the lease (ms of driving) granted to the new command; 0 = none.
  uint32_t on_arrival(uint32_t now_ms) {
    const uint32_t remaining = remaining_ms(now_ms);
    uint32_t earn = 0;
    if (seen_) {
      const uint32_t gap = now_ms - last_arrival_ms_;
      if (gap <= kStallMs) {
        earn = 2u * (gap < kStepCapMs ? gap : kStepCapMs);
      }
    }
    seen_ = true;
    last_arrival_ms_ = now_ms;
    uint32_t lease = remaining + earn;
    if (lease > kMaxMs) lease = kMaxMs;
    expiry_ms_ = now_ms + lease;
    return lease;
  }

  bool valid(uint32_t now_ms) const { return remaining_ms(now_ms) > 0; }

  void reset() {
    seen_ = false;
    expiry_ms_ = 0;
    last_arrival_ms_ = 0;
  }

 private:
  uint32_t remaining_ms(uint32_t now_ms) const {
    const int32_t left = static_cast<int32_t>(expiry_ms_ - now_ms);
    return left > 0 ? static_cast<uint32_t>(left) : 0u;
  }
  volatile uint32_t expiry_ms_ = 0;
  uint32_t last_arrival_ms_ = 0;
  bool seen_ = false;
};
