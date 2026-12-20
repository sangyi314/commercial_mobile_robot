#pragma once

#include <cstddef>
#include <optional>
#include <vector>

#include "cmr_tracking/cv_kalman_filter.hpp"
#include "cmr_tracking/detection.hpp"

namespace cmr::tracking {

constexpr std::size_t max_tracks = 64;

struct AssignmentCosts {
  double unmatched_track{5.0};
  double unmatched_detection{5.0};
};

// A row-major matrix of permitted costs. An empty cell represents a forbidden edge.
std::optional<std::vector<std::optional<std::size_t>>> solve_partial_assignment(
  std::size_t tracks, std::size_t detections, const std::vector<std::optional<double>> & costs,
  const AssignmentCosts & unassignment = {});

struct AssociationParameters {
  double mahalanobis_squared_gate{9.21034};
  double physical_speed_limit{3.0};
  double ambiguity_delta{0.5};
  AssignmentCosts unassignment;
};

bool valid_parameters(const AssociationParameters & parameters) noexcept;

std::optional<bool> passes_physical_gate(
  const PositionMeasurement & previous, const PositionMeasurement & current,
  Nanoseconds age, double speed_limit);

struct AssociationTrack {
  std::uint64_t id;
  FilterState predicted;
  PositionMeasurement last_observation;
  Nanoseconds last_observed;
  bool beyond_usable_age{false};
  bool coasting_potential_dynamic{false};
};

struct CandidateDiagnostic {
  std::uint64_t track_id;
  std::uint32_t detection_id;
  double nis;
  double log_determinant;
  bool statistical_gate;
  bool physical_gate;
  bool ambiguous{false};
  bool matched{false};
};

struct AssociationResult {
  // Each index is relative to the corresponding caller-supplied vector.
  std::vector<std::optional<std::size_t>> detection_for_track;
  std::vector<bool> ambiguous_tracks;
  std::vector<bool> ambiguous_detections;
  std::vector<CandidateDiagnostic> candidates;
};

std::optional<AssociationResult> associate(
  const std::vector<AssociationTrack> & tracks, const std::vector<Detection> & detections,
  const AssociationParameters & parameters = {});

}  // namespace cmr::tracking
