#pragma once

#include <cstdint>
#include <optional>

namespace cmr::tracking {

using Nanoseconds = std::int64_t;

constexpr Nanoseconds future_tolerance_ns = 20'000'000;
constexpr Nanoseconds scan_max_age_ns = 300'000'000;
constexpr Nanoseconds odom_max_age_ns = 200'000'000;
constexpr Nanoseconds imu_max_age_ns = 100'000'000;

enum class StampStatus {accepted, pending, invalid, stale, future, duplicate, out_of_order};

StampStatus classify_measurement_stamp(Nanoseconds stamp, Nanoseconds now,
  std::optional<Nanoseconds> previous, Nanoseconds max_age) noexcept;

std::optional<Nanoseconds> checked_add(Nanoseconds time, Nanoseconds duration) noexcept;

}  // namespace cmr::tracking
