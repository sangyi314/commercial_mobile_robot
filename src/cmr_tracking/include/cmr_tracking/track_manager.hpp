#pragma once

#include "cmr_tracking/track.hpp"

namespace cmr::tracking {

struct TrackingParameters {
  double acceleration_density{0.5};
  double initial_velocity_sigma{1.0};
  AssociationParameters association;
};

struct DetectionFrame {
  Nanoseconds reference_time;
  std::vector<Detection> detections;
  // Valid hits in a partial scan are usable. Its absences do not count toward confirmation.
  bool complete{true};
};

enum class TrackStatus {
  accepted, invalid_measurement, invalid_frame, out_of_order, duplicate_stamp, capacity,
  numerical_error
};

struct TrackUpdate {
  explicit TrackUpdate(TrackStatus initial = TrackStatus::accepted) : status(initial) {}
  TrackStatus status;
  std::vector<std::uint32_t> dropped_detections;
  std::vector<CandidateDiagnostic> candidates;

  bool committed() const noexcept
  {
    return status == TrackStatus::accepted || status == TrackStatus::invalid_measurement;
  }
};

struct TrackSnapshot {
  Nanoseconds reference_time;
  std::vector<Track> tracks;
};

class TrackManager {
public:
  explicit TrackManager(TrackingParameters parameters = {});

  TrackUpdate step(const DetectionFrame & frame);
  void expire_tracks(Nanoseconds published_through);
  std::optional<TrackSnapshot> snapshot(Nanoseconds reference_time) const;
  std::optional<Nanoseconds> reference_time() const noexcept {return reference_time_;}
  double acceleration_density() const noexcept {return parameters_.acceleration_density;}

private:
  TrackingParameters parameters_;
  std::vector<Track> tracks_;
  std::optional<Nanoseconds> reference_time_;
  std::uint64_t last_id_{0};
};

}  // namespace cmr::tracking
