#include "cmr_tracking/prediction.hpp"

#include <algorithm>
#include <functional>

namespace cmr::tracking {

std::optional<Prediction> predict_track(
  const Track & track, double acceleration_density, const Horizons & horizons)
{
  const auto reference = track.filter.reference_time;
  if (track.id == 0 || track.last_observed < 0 || track.last_observed > reference ||
    (track.lifecycle != Lifecycle::confirmed && track.lifecycle != Lifecycle::coasting) ||
    !track.age_eligible() || horizons.front() != 0 ||
    horizons.back() > prediction_horizons.back() ||
    std::adjacent_find(horizons.begin(), horizons.end(), std::greater_equal<>()) != horizons.end())
  {
    return std::nullopt;
  }

  const auto age = track.observation_age();
  const auto expiry = checked_add(reference, std::min(prediction_ttl_ns, max_usable_age_ns - age));
  if (!expiry) {
    return std::nullopt;
  }

  Prediction prediction{age, *expiry, {}};
  for (std::size_t i = 0; i < horizons.size(); ++i) {
    // Each offset starts at the immutable snapshot reference, including h=0.
    const auto future = CvKalmanFilter::predict(
      track.filter, horizons[i] * 1e-9, acceleration_density);
    if (!future) {
      return std::nullopt;
    }
    const auto & state = *future.value;
    const auto position_covariance = state.covariance.topLeftCorner<2, 2>();
    prediction.points[i] = {horizons[i], state.x.head<2>(),
      0.5 * position_covariance + 0.5 * position_covariance.transpose()};
  }
  return prediction;
}

}  // namespace cmr::tracking
