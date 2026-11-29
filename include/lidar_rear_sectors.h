#pragma once

// Rear ring LEDs: min range in 45° wedges at chassis bearings 135° / 180° / 225°
// (0=fwd, 90=left, clockwise). Matches stl19p::Scan bin layout (bin 0 = aft).

#include <cmath>
#include <cstdint>

#include "stl19p.h"

namespace lidar_rear {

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
  out_rear[0] = min_range_wedge(scan, 135.0f);
  out_rear[1] = min_range_wedge(scan, 180.0f);
  out_rear[2] = min_range_wedge(scan, 225.0f);
}

}  // namespace lidar_rear