#pragma once

// Rear ring + /rover/tof/rear_sectors (Pro S3 publishes, T-Display subscribes).
//
// Topic order (chassis bearing, 0° = forward, 90° = port/left, clockwise):
//   data[0]  port-aft wedge minimum range (135°)  — robot's left-rear
//   data[1]  aft (180°)
//   data[2]  starboard-aft wedge minimum range (225°) — robot's right-rear
//
// Lidar bins are extracted in that same geographic order. The WS2812 chain on the
// rear arc is wired opposite to bearing_to_led() on the port/starboard LEDs only;
// paint_rear() uses kRingLedBearingForTopicIndex[] so topic[i] colors the LED
// that physically faces wedge[i] (no extra swap in the subscriber).

#include <cmath>
#include <cstdint>

#include "stl19p.h"

namespace lidar_rear {

// Chassis bearings for each rear_sectors[] element (publisher + lidar wedges).
inline constexpr float kTopicChassisBearingDeg[3] = {135.0f, 180.0f, 225.0f};

// Chassis bearing passed to bearing_to_led() for each topic index on the T-Display.
inline constexpr float kRingLedBearingForTopicIndex[3] = {225.0f, 180.0f, 135.0f};

inline int chassis_bearing_to_bin(float bearing_deg) {
  const float from_fwd = std::fmod(bearing_deg + 360.0f, 360.0f);
  const float bin_f = 250.0f + from_fwd / 360.0f * static_cast<float>(stl19p::kScanBins);
  int bin = static_cast<int>(std::lround(bin_f)) % stl19p::kScanBins;
  if (bin < 0) {
    bin += stl19p::kScanBins;
  }
  return bin;
}

inline float min_range_wedge(const stl19p::Scan& scan, float bearing_deg, float half_deg = 22.5f) {
  const int center = chassis_bearing_to_bin(bearing_deg);
  const int half_bins =
      static_cast<int>(std::lround(half_deg / 360.0f * static_cast<float>(stl19p::kScanBins)));
  float best = -1.0f;
  for (int d = -half_bins; d <= half_bins; d++) {
    const int idx = (center + d + stl19p::kScanBins) % stl19p::kScanBins;
    const float r = scan.ranges[idx];
    if (r > scan.range_min && r <= scan.range_max && !std::isnan(r)) {
      if (best < 0.0f || r < best) {
        best = r;
      }
    }
  }
  return best;
}

inline void sector_mins(const stl19p::Scan& scan, float out_rear[3]) {
  for (uint8_t i = 0; i < 3; i++) {
    out_rear[i] = min_range_wedge(scan, kTopicChassisBearingDeg[i]);
  }
}

}  // namespace lidar_rear