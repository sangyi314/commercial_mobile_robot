#pragma once

#include <bitset>

#include "cmr_tracking/association.hpp"

namespace cmr::tracking {

constexpr Nanoseconds tentative_lifetime_ns = 1'000'000'000;
constexpr Nanoseconds max_usable_age_ns = 1'000'000'000;
constexpr Nanoseconds track_lifetime_ns = 2'000'000'000;
constexpr std::size_t confirmation_window = 5;
constexpr std::size_t confirmation_hits = 3;

enum class Lifecycle : std::uint8_t { tentative, confirmed, coasting };

struct Track {
  std::uint64_t id{0};
  FilterState filter;
  Nanoseconds born_at{0};
  Nanoseconds last_observed{0};
  Lifecycle lifecycle{Lifecycle::tentative};
  std::bitset<confirmation_window> recent_hits;
  PositionMeasurement last_observation;
  Classification classification{Classification::unknown};

  Nanoseconds observation_age() const noexcept {return filter.reference_time - last_observed;}
  bool age_eligible() const noexcept
  {
    return lifecycle != Lifecycle::tentative && observation_age() < max_usable_age_ns;
  }
};

}  // namespace cmr::tracking
