#include "cmr_tracking/track_manager.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace cmr::tracking {
namespace {

constexpr Nanoseconds max_predict_step_ns = 500'000'000;

PositionMeasurement position_measurement(const Detection & detection)
{
  return {detection.centroid, detection.covariance};
}

bool valid_geometry(const Detection & detection)
{
  return detection.extent_min.allFinite() && detection.extent_max.allFinite() &&
         (detection.extent_min.array() <= detection.extent_max.array()).all();
}

bool predict_to(Track & track, Nanoseconds stamp, double density)
{
  while (track.filter.reference_time < stamp) {
    const Nanoseconds step = std::min(stamp - track.filter.reference_time, max_predict_step_ns);
    const auto predicted =
      CvKalmanFilter::predict(track.filter, static_cast<double>(step) / 1'000'000'000.0, density);
    if (!predicted || predicted.value->reference_time != track.filter.reference_time + step) {
      return false;
    }
    track.filter = *predicted.value;
  }
  return true;
}

bool expired(const Track & track, Nanoseconds stamp)
{
  return (track.lifecycle == Lifecycle::tentative && stamp - track.born_at > tentative_lifetime_ns) ||
         stamp - track.last_observed > track_lifetime_ns;
}

void record_measurement(Track & track, const Detection & detection)
{
  track.last_observed = track.filter.reference_time;
  track.last_observation = position_measurement(detection);
  track.classification = detection.classification;
  track.recent_hits <<= 1;
  track.recent_hits.set(0);
  if (track.lifecycle != Lifecycle::tentative || track.recent_hits.count() >= confirmation_hits) {
    track.lifecycle = Lifecycle::confirmed;
  }
}

}  // namespace

TrackManager::TrackManager(TrackingParameters parameters)
: parameters_(parameters)
{
  const double variance = parameters_.initial_velocity_sigma * parameters_.initial_velocity_sigma;
  if (!std::isfinite(parameters_.acceleration_density) || parameters_.acceleration_density < 0.0 ||
    !std::isfinite(variance) || variance <= 0.0 || parameters_.initial_velocity_sigma <= 0.0 ||
    !valid_parameters(parameters_.association))
  {
    throw std::invalid_argument("invalid tracking parameters");
  }
}

TrackUpdate TrackManager::step(const DetectionFrame & frame)
{
  const auto stamp = frame.reference_time;
  if (stamp < 0) {
    return TrackUpdate(TrackStatus::invalid_frame);
  }
  if (reference_time_ && stamp <= *reference_time_) {
    return TrackUpdate(stamp == *reference_time_ ? TrackStatus::duplicate_stamp :
      TrackStatus::out_of_order);
  }
  if (frame.detections.size() > max_detections) {
    return TrackUpdate(TrackStatus::capacity);
  }

  TrackUpdate result;
  std::vector<Detection> detections = frame.detections;
  std::sort(detections.begin(), detections.end(),
    [](const Detection & first, const Detection & other) {return first.id < other.id;});
  std::uint32_t previous_id = 0;
  for (const auto & detection : detections) {
    if (detection.id == 0 || detection.id == previous_id ||
      detection.classification > Classification::unknown)
    {
      return TrackUpdate(TrackStatus::invalid_frame);
    }
    previous_id = detection.id;
  }
  detections.erase(std::remove_if(detections.begin(), detections.end(),
    [&](const Detection & detection) {
      if (!valid_geometry(detection) ||
        !CvKalmanFilter::valid_measurement(position_measurement(detection)))
      {
        result.dropped_detections.push_back(detection.id);
        return true;
      }
      return detection.classification == Classification::static_supported;
    }), detections.end());

  const bool complete = frame.complete && result.dropped_detections.empty();
  std::vector<Track> active;
  active.reserve(max_tracks);
  std::vector<AssociationTrack> predictions;
  predictions.reserve(tracks_.size());
  for (const auto & track : tracks_) {
    if (expired(track, stamp)) {
      continue;
    }
    active.push_back(track);
    if (!predict_to(active.back(), stamp, parameters_.acceleration_density)) {
      return TrackUpdate(TrackStatus::numerical_error);
    }
    predictions.push_back({track.id, active.back().filter, track.last_observation,
      track.last_observed, stamp - track.last_observed >= max_usable_age_ns,
      track.classification == Classification::potential_dynamic &&
      (track.lifecycle == Lifecycle::coasting ||
      (track.lifecycle == Lifecycle::confirmed &&
      stamp - track.last_observed > scan_max_age_ns))});
  }

  auto association = associate(predictions, detections, parameters_.association);
  if (!association) {
    return TrackUpdate(TrackStatus::numerical_error);
  }
  std::vector<bool> matched(detections.size());
  for (std::size_t i = 0; i < active.size(); ++i) {
    auto & track = active[i];
    if (const auto selected = association->detection_for_track[i]) {
      const auto & detection = detections[*selected];
      const auto measurement = CvKalmanFilter::correct(track.filter, position_measurement(detection));
      if (!measurement) {
        return TrackUpdate(TrackStatus::numerical_error);
      }
      track.filter = measurement.value->state;
      record_measurement(track, detection);
      matched[*selected] = true;
    } else {
      if (complete) {
        track.recent_hits <<= 1;
      }
      if (track.lifecycle != Lifecycle::tentative) {
        track.lifecycle = Lifecycle::coasting;
      }
    }
  }

  auto last_id = last_id_;
  const double velocity_sigma = parameters_.initial_velocity_sigma;
  for (std::size_t i = 0; i < detections.size(); ++i) {
    if (matched[i] || association->ambiguous_detections[i]) {
      continue;
    }
    if (active.size() == max_tracks || last_id == std::numeric_limits<std::uint64_t>::max()) {
      return TrackUpdate(TrackStatus::capacity);
    }
    const auto & detection = detections[i];
    Track newborn;
    newborn.id = ++last_id;
    newborn.born_at = stamp;
    newborn.filter.reference_time = stamp;
    newborn.filter.x.head<2>() = detection.centroid;
    newborn.filter.covariance.topLeftCorner<2, 2>() =
      0.5 * detection.covariance + 0.5 * detection.covariance.transpose();
    newborn.filter.covariance.bottomRightCorner<2, 2>().diagonal().setConstant(
      velocity_sigma * velocity_sigma);
    if (!CvKalmanFilter::valid_state(newborn.filter)) {
      return TrackUpdate(TrackStatus::numerical_error);
    }
    record_measurement(newborn, detection);
    active.push_back(std::move(newborn));
  }

  if (!result.dropped_detections.empty()) {
    result.status = TrackStatus::invalid_measurement;
  }
  result.candidates = std::move(association->candidates);
  tracks_.swap(active);
  last_id_ = last_id;
  reference_time_ = stamp;
  return result;
}

void TrackManager::expire_tracks(Nanoseconds published_through)
{
  // A published expiry must remain final even if a delayed scan falls
  // inside the old track's lifetime. This does not advance the filter.
  tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(),
    [published_through](const Track & track) {return expired(track, published_through);}),
    tracks_.end());
}

std::optional<TrackSnapshot> TrackManager::snapshot(Nanoseconds stamp) const
{
  if (!reference_time_ || stamp < *reference_time_) {
    return std::nullopt;
  }
  TrackSnapshot result{stamp, {}};
  result.tracks.reserve(tracks_.size());
  for (const auto & track : tracks_) {
    if (!expired(track, stamp)) {
      result.tracks.push_back(track);
      if (!predict_to(result.tracks.back(), stamp, parameters_.acceleration_density)) {
        return std::nullopt;
      }
    }
  }
  return result;
}

}  // namespace cmr::tracking
