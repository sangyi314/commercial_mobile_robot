#pragma once

#include <Eigen/Core>

#include <cstddef>
#include <cstdint>
#include <vector>

#include "cmr_tracking/time_contract.hpp"

namespace cmr::tracking {

constexpr std::size_t max_scan_beams = 4096;
constexpr double full_turn = 6.2831853071795864769;

enum class TimingMode : std::uint8_t { per_beam, instantaneous_model, unknown };
enum class ScanStatus { valid, geometry, timing, capacity };
enum class RangeStatus { valid, nonfinite, outside_limits };

struct ScanView {
  Nanoseconds stamp;
  double angle_min;
  double angle_max;
  double angle_increment;
  double range_min;
  double range_max;
  double scan_time;
  double time_increment;
  const std::vector<float> & ranges;
};

struct ScanLayout {
  ScanStatus status{ScanStatus::geometry};
  TimingMode mode{TimingMode::unknown};
  Nanoseconds end{-1};
  double time_increment_ns{0.0};
  double seam_angle{-1.0};

  // The validated layout has checked the timestamp of the final beam.
  Nanoseconds beam_stamp(Nanoseconds start, std::size_t index) const noexcept;
};

struct Beam {
  std::uint32_t index;
  RangeStatus validity;
  double range;
  // Unit radial and tangent directions in the laser plane.
  Eigen::Vector2d radial{Eigen::Vector2d::Zero()};
};

ScanLayout validate_scan(const ScanView & scan, bool instantaneous_qualified) noexcept;
Eigen::Vector2d polar_to_cartesian(double range, double angle) noexcept;
std::vector<Beam> project_scan(const ScanView & scan, const ScanLayout & layout);

}  // namespace cmr::tracking
