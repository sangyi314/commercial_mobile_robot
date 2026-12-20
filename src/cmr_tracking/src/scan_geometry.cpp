#include "cmr_tracking/scan_geometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace cmr::tracking {

Nanoseconds ScanLayout::beam_stamp(Nanoseconds start, std::size_t index) const noexcept
{
  return start + static_cast<Nanoseconds>(
    std::llround(static_cast<long double>(index) * time_increment_ns));
}

ScanLayout validate_scan(const ScanView & scan, bool instantaneous_qualified) noexcept
{
  ScanLayout result;
  const std::size_t size = scan.ranges.size();
  if (size > max_scan_beams) {
    result.status = ScanStatus::capacity;
    return result;
  }
  if (!std::isfinite(scan.angle_min) || !std::isfinite(scan.angle_max) ||
    !std::isfinite(scan.angle_increment) || std::abs(scan.angle_increment) > full_turn ||
    !std::isfinite(scan.range_min) || !std::isfinite(scan.range_max) ||
    scan.range_min < 0.0 || scan.range_max <= scan.range_min ||
    (size > 1 && scan.angle_increment == 0.0))
  {
    return result;
  }
  const double span = size > 1 ? (size - 1) * scan.angle_increment : 0.0;
  const double last = scan.angle_min + span;
  // LaserScan wire fields are float32, independently rounded by the driver.
  const double tolerance = 8.0 * std::numeric_limits<float>::epsilon() *
    std::max({1.0, std::abs(scan.angle_min), std::abs(scan.angle_max), std::abs(span)});
  if (size != 0 && (std::abs(last - scan.angle_max) > tolerance ||
    std::abs(span) > full_turn + 1e-6))
  {
    return result;
  }
  const double seam = full_turn - std::abs(span);
  if (size > 2 && std::abs(seam) <= std::abs(scan.angle_increment) + 1e-6) {
    result.seam_angle = std::abs(seam);
  }

  result.status = ScanStatus::timing;
  if (scan.stamp < 0 || !std::isfinite(scan.scan_time) || scan.scan_time < 0.0 ||
    !std::isfinite(scan.time_increment) || scan.time_increment < 0.0)
  {
    return result;
  }
  if (scan.time_increment == 0.0) {
    if (!instantaneous_qualified || scan.scan_time != 0.0) {
      return result;
    }
    result.mode = TimingMode::instantaneous_model;
    result.end = scan.stamp;
  } else {
    const double step_ns = scan.time_increment * 1e9;
    const long double duration_ns = std::round(
      static_cast<long double>(step_ns) * (size > 0 ? size - 1 : 0));
    if (!std::isfinite(step_ns) || step_ns < 1.0 ||
      duration_ns >= static_cast<long double>(std::numeric_limits<Nanoseconds>::max()) ||
      (scan.scan_time > 0 && duration_ns > scan.scan_time * 1e9 + 1e3))
    {
      return result;
    }
    const auto end = checked_add(scan.stamp, static_cast<Nanoseconds>(duration_ns));
    if (!end) {
      return result;
    }
    result.time_increment_ns = step_ns;
    result.mode = TimingMode::per_beam;
    result.end = *end;
  }
  result.status = ScanStatus::valid;
  return result;
}

Eigen::Vector2d polar_to_cartesian(double range, double angle) noexcept
{
  return {range * std::cos(angle), range * std::sin(angle)};
}

std::vector<Beam> project_scan(const ScanView & scan, const ScanLayout & layout)
{
  std::vector<Beam> beams;
  if (layout.status != ScanStatus::valid) {
    return beams;
  }
  beams.reserve(scan.ranges.size());
  for (std::uint32_t index = 0; index < scan.ranges.size(); ++index) {
    const double range = scan.ranges[index];
    if (!std::isfinite(range)) {
      beams.push_back({index, RangeStatus::nonfinite, 0.0});
    } else if (range < scan.range_min || range > scan.range_max) {
      beams.push_back({index, RangeStatus::outside_limits, 0.0});
    } else {
      beams.push_back({index, RangeStatus::valid, range, polar_to_cartesian(
          1.0, scan.angle_min + index * scan.angle_increment)});
    }
  }
  return beams;
}

}  // namespace cmr::tracking
