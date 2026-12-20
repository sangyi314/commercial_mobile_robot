#include "cmr_tracking/association.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace cmr::tracking {
namespace {

constexpr double forbidden_cost = 1e9;
constexpr double largest_edge_cost = forbidden_cost / (max_tracks + max_detections);

bool valid_cost(double cost) noexcept
{
  return std::isfinite(cost) && cost >= 0.0 && cost < largest_edge_cost;
}

// Successive shortest augmenting paths on the square assignment graph.
// Row/column potentials keep reduced costs nonnegative in exact arithmetic.
// Ascending column traversal with strict comparisons resolves equal costs.
std::vector<std::size_t> minimum_assignment(
  const std::vector<double> & square, std::size_t size)
{
  std::vector<double> row_potential(size + 1), column_potential(size + 1);
  std::vector<std::size_t> row_for_column(size + 1), predecessor(size + 1);
  std::vector<double> reduced_distance(size + 1);
  std::vector<bool> visited(size + 1);
  for (std::size_t row = 1; row <= size; ++row) {
    row_for_column[0] = row;
    std::size_t column = 0;
    std::fill(reduced_distance.begin(), reduced_distance.end(),
      std::numeric_limits<double>::infinity());
    std::fill(visited.begin(), visited.end(), false);
    do {
      visited[column] = true;
      const auto current_row = row_for_column[column];
      double next_distance = std::numeric_limits<double>::infinity();
      std::size_t next_column = 0;
      for (std::size_t scan = 1; scan <= size; ++scan) {
        if (visited[scan]) {
          continue;
        }
        const double reduced = square[(current_row - 1) * size + scan - 1] -
          row_potential[current_row] - column_potential[scan];
        if (reduced < reduced_distance[scan]) {
          reduced_distance[scan] = reduced;
          predecessor[scan] = column;
        }
        if (reduced_distance[scan] < next_distance) {
          next_distance = reduced_distance[scan];
          next_column = scan;
        }
      }
      for (std::size_t scan = 0; scan <= size; ++scan) {
        if (visited[scan]) {
          row_potential[row_for_column[scan]] += next_distance;
          column_potential[scan] -= next_distance;
        } else {
          reduced_distance[scan] -= next_distance;
        }
      }
      column = next_column;
    } while (row_for_column[column] != 0);
    do {
      const auto previous = predecessor[column];
      row_for_column[column] = row_for_column[previous];
      column = previous;
    } while (column != 0);
  }
  std::vector<std::size_t> column_for_row(size);
  for (std::size_t column = 1; column <= size; ++column) {
    column_for_row[row_for_column[column] - 1] = column - 1;
  }
  return column_for_row;
}

template<class Item>
std::optional<std::vector<std::size_t>> id_order(const std::vector<Item> & items)
{
  std::vector<std::size_t> order(items.size());
  std::iota(order.begin(), order.end(), 0);
  std::sort(order.begin(), order.end(),
    [&](std::size_t left, std::size_t right) {return items[left].id < items[right].id;});
  for (std::size_t i = 0; i < order.size(); ++i) {
    if (items[order[i]].id == 0 ||
      (i > 0 && items[order[i - 1]].id == items[order[i]].id))
    {
      return std::nullopt;
    }
  }
  return order;
}

std::optional<double> largest_sigma(const Eigen::Matrix2d & covariance)
{
  if (!covariance.allFinite()) {
    return std::nullopt;
  }
  const double scale = covariance.cwiseAbs().maxCoeff();
  if (scale == 0.0) {
    return std::nullopt;
  }
  const Eigen::Matrix2d normalized = covariance / scale;
  const double off_diagonal = 0.5 * normalized(1, 0) + 0.5 * normalized(0, 1);
  const double eigenvalue = 0.5 * (normalized.trace() +
    std::hypot(normalized(0, 0) - normalized(1, 1), 2.0 * off_diagonal));
  const double sigma = std::sqrt(scale) * std::sqrt(eigenvalue);
  return std::isfinite(sigma) && sigma > 0.0 ? std::optional<double>(sigma) : std::nullopt;
}

bool covers_predicted_position(const Detection & detection, const Eigen::Vector2d & position)
{
  // Cluster extent is geometry. An uncertain ego pose alone does not make
  // a small cluster cover a second predicted position.
  return (position.array() >= detection.extent_min.array()).all() &&
         (position.array() <= detection.extent_max.array()).all();
}

}  // namespace

std::optional<std::vector<std::optional<std::size_t>>> solve_partial_assignment(
  std::size_t tracks, std::size_t detections, const std::vector<std::optional<double>> & costs,
  const AssignmentCosts & unassignment)
{
  if (tracks > max_tracks || detections > max_detections || costs.size() != tracks * detections ||
    !valid_cost(unassignment.unmatched_track) || !valid_cost(unassignment.unmatched_detection))
  {
    return std::nullopt;
  }
  std::vector<std::optional<std::size_t>> selected(tracks);
  if (tracks == 0 || detections == 0) {
    return selected;
  }
  const std::size_t size = tracks + detections;
  std::vector<double> square(size * size, forbidden_cost);
  for (std::size_t row = 0; row < tracks; ++row) {
    for (std::size_t column = 0; column < detections; ++column) {
      const auto & cost = costs[row * detections + column];
      if (cost) {
        if (!valid_cost(*cost)) {
          return std::nullopt;
        }
        square[row * size + column] = *cost;
      }
    }
    square[row * size + detections + row] = unassignment.unmatched_track;
  }
  for (std::size_t row = tracks; row < size; ++row) {
    square[row * size + row - tracks] = unassignment.unmatched_detection;
    std::fill(square.begin() + row * size + detections, square.begin() + (row + 1) * size, 0.0);
  }
  const auto square_assignment = minimum_assignment(square, size);
  std::vector<bool> used(size);
  for (std::size_t row = 0; row < size; ++row) {
    const std::size_t column = square_assignment[row];
    if (column >= size || used[column] || square[row * size + column] == forbidden_cost) {
      return std::nullopt;
    }
    used[column] = true;
    if (row < tracks && column < detections) {
      selected[row] = column;
    }
  }
  return selected;
}

bool valid_parameters(const AssociationParameters & parameters) noexcept
{
  return valid_cost(parameters.mahalanobis_squared_gate) &&
         std::isfinite(parameters.physical_speed_limit) && parameters.physical_speed_limit > 0.0 &&
         valid_cost(parameters.ambiguity_delta) &&
         valid_cost(parameters.unassignment.unmatched_track) &&
         valid_cost(parameters.unassignment.unmatched_detection);
}

std::optional<bool> passes_physical_gate(
  const PositionMeasurement & previous, const PositionMeasurement & current,
  Nanoseconds age, double speed_limit)
{
  const auto sigma = largest_sigma(previous.covariance + current.covariance);
  const Eigen::Vector2d delta = current.position - previous.position;
  if (!sigma || !delta.allFinite() || age < 0) {
    return std::nullopt;
  }
  const double limit = speed_limit * (static_cast<double>(age) / 1'000'000'000.0) + 3.0 * *sigma;
  const double distance = std::hypot(delta.x(), delta.y());
  if (!std::isfinite(limit) || !std::isfinite(distance)) {
    return std::nullopt;
  }
  return distance <= limit;
}

std::optional<AssociationResult> associate(
  const std::vector<AssociationTrack> & tracks, const std::vector<Detection> & detections,
  const AssociationParameters & parameters)
{
  const std::size_t rows = tracks.size();
  const std::size_t columns = detections.size();
  if (rows > max_tracks || columns > max_detections || !valid_parameters(parameters)) {
    return std::nullopt;
  }
  const auto track_order = id_order(tracks);
  const auto detection_order = id_order(detections);
  if (!track_order || !detection_order) {
    return std::nullopt;
  }

  AssociationResult result;
  result.detection_for_track.resize(rows);
  result.ambiguous_tracks.resize(rows);
  result.ambiguous_detections.resize(columns);
  result.candidates.reserve(rows * columns);
  std::vector<std::optional<double>> costs(rows * columns);
  std::vector<std::vector<std::size_t>> covered_tracks(columns);
  std::vector<std::optional<std::size_t>> best_columns(rows);
  std::vector<bool> blocked_by_ambiguity(rows);
  for (auto index : *detection_order) {
    const auto & detection = detections[index];
    if (!detection.extent_min.allFinite() || !detection.extent_max.allFinite() ||
      (detection.extent_min.array() > detection.extent_max.array()).any() ||
      !CvKalmanFilter::valid_measurement({detection.centroid, detection.covariance}))
    {
      return std::nullopt;
    }
  }

  for (std::size_t row = 0; row < rows; ++row) {
    const auto track_index = (*track_order)[row];
    const auto & track = tracks[track_index];
    if (!CvKalmanFilter::valid_state(track.predicted) ||
      !CvKalmanFilter::valid_measurement(track.last_observation) ||
      track.last_observed < 0 || track.last_observed > track.predicted.reference_time)
    {
      return std::nullopt;
    }
    const Nanoseconds age = track.predicted.reference_time - track.last_observed;
    double best = std::numeric_limits<double>::infinity();
    double second = best;
    for (std::size_t column = 0; column < columns; ++column) {
      const auto & detection = detections[(*detection_order)[column]];
      const PositionMeasurement measurement{detection.centroid, detection.covariance};
      const auto terms = CvKalmanFilter::innovation(track.predicted, measurement);
      const auto physical = passes_physical_gate(
        track.last_observation, measurement, age, parameters.physical_speed_limit);
      if (!terms || !physical) {
        return std::nullopt;
      }
      const double nis = terms.value->nis;
      const bool statistical = nis <= parameters.mahalanobis_squared_gate;
      result.candidates.push_back({track.id, detection.id, nis, terms.value->log_determinant,
        statistical, *physical});
      if (!statistical || !*physical) {
        continue;
      }
      const bool covers_prediction = covers_predicted_position(
        detection, track.predicted.x.head<2>());
      // An UNKNOWN cluster away from the predicted support is insufficient
      // to restore a POTENTIAL_DYNAMIC identity after a missed observation.
      if (track.coasting_potential_dynamic && detection.classification == Classification::unknown &&
        !covers_prediction)
      {
        result.candidates.back().ambiguous = true;
        result.ambiguous_detections[(*detection_order)[column]] = true;
        blocked_by_ambiguity[track_index] = true;
        continue;
      }
      costs[row * columns + column] = nis;
      if (nis < best) {
        second = best;
        best = nis;
        best_columns[row] = column;
      } else if (nis < second) {
        second = nis;
      }
      if (covers_prediction) {
        covered_tracks[column].push_back(track_index);
      }
    }
    if (std::isfinite(second) && second - best < parameters.ambiguity_delta) {
      result.ambiguous_tracks[track_index] = true;
      for (std::size_t column = 0; column < columns; ++column) {
        const auto & cost = costs[row * columns + column];
        if (cost && *cost - best < parameters.ambiguity_delta) {
          result.ambiguous_detections[(*detection_order)[column]] = true;
        }
      }
    }
  }
  for (std::size_t column = 0; column < columns; ++column) {
    if (covered_tracks[column].size() >= 2) {
      result.ambiguous_detections[(*detection_order)[column]] = true;
      for (auto track_index : covered_tracks[column]) {
        result.ambiguous_tracks[track_index] = true;
      }
    }
  }

  // When a stale and a fresher track both prefer the same observation, the
  // remaining weaker edges cannot establish that the stale identity returned.
  // Preserve the fresher track's edges and let the full assignment choose.
  for (std::size_t row = 0; row < rows; ++row) {
    const auto track_index = (*track_order)[row];
    if (!tracks[track_index].beyond_usable_age || !best_columns[row]) {
      continue;
    }
    for (std::size_t other = 0; other < rows; ++other) {
      const auto other_index = (*track_order)[other];
      if (!tracks[other_index].beyond_usable_age && !result.ambiguous_tracks[other_index] &&
        best_columns[other] == best_columns[row])
      {
        result.ambiguous_tracks[track_index] = true;
        break;
      }
    }
  }

  for (std::size_t row = 0; row < rows; ++row) {
    const auto track_index = (*track_order)[row];
    for (std::size_t column = 0; column < columns; ++column) {
      const auto edge = row * columns + column;
      // Two similar measurements disable this track's edges. Only a shared
      // physical cluster also disables other tracks' edges to the measurement.
      if (costs[edge] && (result.ambiguous_tracks[track_index] || covered_tracks[column].size() >= 2))
      {
        costs[edge].reset();
        result.candidates[edge].ambiguous = true;
        blocked_by_ambiguity[track_index] = true;
      }
    }
  }

  const auto selected = solve_partial_assignment(rows, columns, costs, parameters.unassignment);
  if (!selected) {
    return std::nullopt;
  }
  for (std::size_t row = 0; row < rows; ++row) {
    const auto track_index = (*track_order)[row];
    if ((*selected)[row]) {
      const auto column = *(*selected)[row];
      result.detection_for_track[track_index] = (*detection_order)[column];
      result.candidates[row * columns + column].matched = true;
    } else if (blocked_by_ambiguity[track_index]) {
      result.ambiguous_tracks[track_index] = true;
    }
  }
  return result;
}

}  // namespace cmr::tracking
