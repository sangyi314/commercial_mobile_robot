#pragma once

#include <array>
#include <optional>

#include "cmr_tracking/track.hpp"

namespace cmr::tracking {

using Horizons = std::array<Nanoseconds, 7>;
inline constexpr Horizons prediction_horizons{
  0, 500'000'000, 1'000'000'000, 1'500'000'000, 2'000'000'000, 2'500'000'000, 3'000'000'000};
inline constexpr Nanoseconds prediction_ttl_ns = 200'000'000;

struct PredictionPoint {
  Nanoseconds offset;
  Eigen::Vector2d position;
  Eigen::Matrix2d covariance;
};

struct Prediction {
  Nanoseconds observation_age;
  Nanoseconds valid_until;
  std::array<PredictionPoint, prediction_horizons.size()> points;
};

std::optional<Prediction> predict_track(
  const Track & track, double acceleration_density,
  const Horizons & horizons = prediction_horizons);

}  // namespace cmr::tracking
