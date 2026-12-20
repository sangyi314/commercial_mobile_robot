#include <limits>

#include "cmr_tracking/time_contract.hpp"

namespace cmr::tracking {

StampStatus classify_measurement_stamp(Nanoseconds stamp, Nanoseconds now,
  std::optional<Nanoseconds> previous, Nanoseconds max_age) noexcept
{
  if (stamp < 0 || now < 0 || max_age < 0 || (previous && *previous < 0)) {
    return StampStatus::invalid;
  }
  if (previous && stamp <= *previous) {
    return stamp == *previous ? StampStatus::duplicate : StampStatus::out_of_order;
  }
  if (stamp > now) {
    return stamp - now <= future_tolerance_ns ? StampStatus::pending : StampStatus::future;
  }
  return now - stamp <= max_age ? StampStatus::accepted : StampStatus::stale;
}

std::optional<Nanoseconds> checked_add(Nanoseconds time, Nanoseconds duration) noexcept
{
  if (time < 0 || duration < 0 || time > std::numeric_limits<Nanoseconds>::max() - duration) {
    return std::nullopt;
  }
  return time + duration;
}

}  // namespace cmr::tracking
