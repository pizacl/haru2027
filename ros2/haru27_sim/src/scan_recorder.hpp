#pragma once

#include <haru27_navigation/scan_matcher.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

namespace haru27_sim {

// Packed little-endian records: <I6d, then one <4fB per measured return.
class ScanRecorder {
 public:
  explicit ScanRecorder(const std::string& path) {
    stream_.exceptions(std::ios::failbit | std::ios::badbit);
    stream_.open(path, std::ios::binary);
  }

  void write(double available, double reference, haru27_navigation::Pose pose, double bias,
             const std::vector<haru27_navigation::ScanPoint>& points) {
    static_assert(sizeof(float) == 4 && sizeof(double) == 8 &&
                  std::numeric_limits<float>::is_iec559 && std::numeric_limits<double>::is_iec559);
    buffer_.resize(52 + 17 * points.size());
    auto* dst = buffer_.data();
    const std::uint16_t one = 1;
    const bool little_endian = *reinterpret_cast<const unsigned char*>(&one) == 1;
    const auto put = [&](auto value) {
      std::memcpy(dst, &value, sizeof(value));
      if (!little_endian) std::reverse(dst, dst + sizeof(value));
      dst += sizeof(value);
    };
    put(static_cast<std::uint32_t>(points.size()));
    put(available);
    put(reference);
    put(pose.x);
    put(pose.y);
    put(pose.yaw);
    put(bias);
    for (std::size_t i = 0; i < points.size(); ++i) {
      const auto& p = points[i];
      const double dx = p.x - p.ox, dy = p.y - p.oy;
      const double scale = bias / std::hypot(dx, dy);  // measured ranges are >= 100 mm
      put(static_cast<float>(p.x - scale * dx));
      put(static_cast<float>(p.y - scale * dy));
      put(static_cast<float>(p.ox));
      put(static_cast<float>(p.oy));
      put(inliers[i]);
    }
    stream_.write(buffer_.data(), static_cast<std::streamsize>(buffer_.size()));
  }

  std::vector<std::uint8_t> inliers;

 private:
  std::ofstream stream_;
  std::vector<char> buffer_;
};

}  // namespace haru27_sim
