#include "cmr_tracking/association.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <random>

namespace cmr::tracking {
namespace {

using Costs = std::vector<std::optional<double>>;

double partial_oracle(
  const Costs & costs, std::size_t rows, std::size_t columns, const AssignmentCosts & penalties,
  std::size_t row = 0, unsigned used = 0, std::size_t matches = 0)
{
  if (row == rows) {
    return (columns - matches) * penalties.unmatched_detection;
  }
  double best = penalties.unmatched_track +
    partial_oracle(costs, rows, columns, penalties, row + 1, used, matches);
  for (std::size_t column = 0; column < columns; ++column) {
    const auto & edge = costs[row * columns + column];
    if (edge && (used & (1U << column)) == 0) {
      best = std::min(best, *edge +
        partial_oracle(costs, rows, columns, penalties, row + 1, used | (1U << column),
          matches + 1));
    }
  }
  return best;
}

void verify_optimality(
  const Costs & costs, std::size_t rows, std::size_t columns, const AssignmentCosts & penalties = {})
{
  const auto result = solve_partial_assignment(rows, columns, costs, penalties);
  ASSERT_TRUE(result);
  ASSERT_EQ(result->size(), rows);
  std::vector<bool> seen(columns);
  std::size_t chosen = 0;
  double total = 0.0;
  for (std::size_t row = 0; row < rows; ++row) {
    if ((*result)[row]) {
      const std::size_t column = *(*result)[row];
      ASSERT_LT(column, columns);
      ASSERT_FALSE(seen[column]);
      seen[column] = true;
      const auto & edge = costs[row * columns + column];
      ASSERT_TRUE(edge);
      total += *edge;
      ++chosen;
    } else {
      total += penalties.unmatched_track;
    }
  }
  total += (columns - chosen) * penalties.unmatched_detection;
  EXPECT_NEAR(total, partial_oracle(costs, rows, columns, penalties), 1e-10);
}

Detection detection(std::uint32_t id, double x, double variance = 0.01, double extent = 0.01)
{
  return {id, {x, 0.0}, {x - extent, -extent}, {x + extent, extent},
    variance * Eigen::Matrix2d::Identity(), 5, {0, 4}, Classification::potential_dynamic, 0};
}

AssociationTrack candidate(
  std::uint64_t id, double x, double variance, double last_variance = 0.01,
  Nanoseconds stamp = 1'000'000'000)
{
  return {id, {Eigen::Vector4d(x, 0, 0, 0), variance * Eigen::Matrix4d::Identity(), stamp},
    {{x, 0}, last_variance * Eigen::Matrix2d::Identity()}, 0};
}

TEST(P203, AssignmentOracle)
{
  std::mt19937 rng(20304);
  std::uniform_int_distribution<int> price(-3, 25);
  for (std::size_t rows = 0; rows <= 7; ++rows) {
    for (std::size_t columns = 0; columns <= 7; ++columns) {
      for (unsigned sample = 0; sample < 10; ++sample) {
        SCOPED_TRACE(::testing::Message() << rows << 'x' << columns << '/' << sample);
        Costs costs(rows * columns);
        for (auto & cost : costs) {
          const int value = price(rng);
          if (value >= 0) {
            cost = value / 2.0;
          }
        }
        verify_optimality(costs, rows, columns, sample % 2 == 0 ?
          AssignmentCosts{} : AssignmentCosts{1.75, 6.25});
      }
    }
  }
  const auto greedy_counterexample = solve_partial_assignment(2, 2, {1.0, 2.0, 1.1, 9.0});
  ASSERT_TRUE(greedy_counterexample);
  EXPECT_EQ((*greedy_counterexample)[0], 1U);
  EXPECT_EQ((*greedy_counterexample)[1], 0U);
  verify_optimality({std::nullopt, std::nullopt, std::nullopt}, 1, 3);
  verify_optimality({10.01}, 1, 1);
  verify_optimality({std::nullopt, 1, 9, 4, std::nullopt, 1}, 3, 2);
  EXPECT_FALSE(solve_partial_assignment(65, 0, {}));
  EXPECT_FALSE(solve_partial_assignment(1, 1, {std::numeric_limits<double>::infinity()}));

  AssociationParameters tie_allowed;
  tie_allowed.ambiguity_delta = 0.0;
  const auto tie = associate({candidate(3, -0.02, 0.01), candidate(1, 0.02, 0.01)},
    {detection(4, 0.0), detection(2, 0.0)}, tie_allowed);
  const auto reversed = associate({candidate(1, 0.02, 0.01), candidate(3, -0.02, 0.01)},
    {detection(2, 0.0), detection(4, 0.0)}, tie_allowed);
  ASSERT_TRUE(tie && reversed);
  ASSERT_TRUE(tie->detection_for_track[0] && reversed->detection_for_track[1]);
  EXPECT_EQ(*tie->detection_for_track[0] + *reversed->detection_for_track[1], 1U);
}

TEST(P203, GatingSquared)
{
  const AssociationParameters config;
  for (double offset : {-1e-7, 0.0, 1e-7}) {
    const double nis = config.mahalanobis_squared_gate + offset;
    auto measurement = detection(1, nis, 1.0);
    measurement.covariance(0, 0) = nis;
    const auto result = associate({candidate(1, 0.0, 0.0, 1.0, 3'000'000'000)}, {measurement});
    ASSERT_TRUE(result);
    ASSERT_EQ(result->candidates.size(), 1U);
    EXPECT_DOUBLE_EQ(result->candidates[0].nis, nis);
    EXPECT_EQ(result->candidates[0].statistical_gate, offset <= 0.0);
    EXPECT_TRUE(result->candidates[0].physical_gate);
    EXPECT_EQ(result->detection_for_track[0].has_value(), offset <= 0.0);
  }

  for (double offset : {-1e-7, 0.0, 1e-7}) {
    const auto result = associate({candidate(1, 0.0, 1e4, 0.5)},
      {detection(1, 6.0 + offset, 0.5)});
    ASSERT_TRUE(result);
    EXPECT_TRUE(result->candidates[0].statistical_gate);
    EXPECT_EQ(result->candidates[0].physical_gate, offset <= 0.0);
    EXPECT_EQ(result->detection_for_track[0].has_value(), offset <= 0.0);
  }
  auto far_from_last = candidate(1, 0.0, 1e4, 0.01, 400'000'000);
  far_from_last.last_observed = 300'000'000;
  far_from_last.last_observation.position.x() = -10.0;
  const auto near_prediction = associate({far_from_last}, {detection(1, 0.0)});
  ASSERT_TRUE(near_prediction);
  EXPECT_TRUE(near_prediction->candidates[0].statistical_gate);
  EXPECT_FALSE(near_prediction->candidates[0].physical_gate);
}

TEST(P203, Ambiguity)
{
  const auto merge = associate({candidate(1, -0.1, 0.1), candidate(2, 0.1, 0.1),
      candidate(3, 1.0, 0.01)},
    {detection(3, 0, 0.01, 0.12), detection(2, 1.01)});
  ASSERT_TRUE(merge);
  EXPECT_TRUE(merge->ambiguous_tracks[0]);
  EXPECT_TRUE(merge->ambiguous_tracks[1]);
  EXPECT_TRUE(merge->ambiguous_detections[0]);
  EXPECT_EQ(merge->detection_for_track[0], std::nullopt);
  EXPECT_EQ(merge->detection_for_track[1], std::nullopt);
  EXPECT_EQ(merge->detection_for_track[2], 1U);

  const auto double_candidate = associate({candidate(7, 0.0, 0.1)},
    {detection(2, 0.05), detection(1, -0.05)});
  ASSERT_TRUE(double_candidate);
  EXPECT_TRUE(double_candidate->ambiguous_tracks[0]);
  EXPECT_TRUE(double_candidate->ambiguous_detections[0]);
  EXPECT_TRUE(double_candidate->ambiguous_detections[1]);
  EXPECT_EQ(double_candidate->detection_for_track[0], std::nullopt);

  const auto independent_track = associate(
    {candidate(1, 0.7, 1.0), candidate(2, 0.0, 0.002)},
    {detection(1, 0.0), detection(2, 0.5)});
  ASSERT_TRUE(independent_track);
  EXPECT_TRUE(independent_track->ambiguous_tracks[0]);
  EXPECT_FALSE(independent_track->ambiguous_tracks[1]);
  EXPECT_FALSE(independent_track->detection_for_track[0]);
  EXPECT_EQ(independent_track->detection_for_track[1], 0U);

  // A returning identity and a recently observed track favor det 1.
  // Without the stale-identity conflict rule det 2 becomes a forced fallback.
  auto returning = candidate(50, 2.17, 0.84, 0.01, 2'000'000'000);
  returning.last_observed = 400'000'000;
  const auto recent = candidate(5, 1.89, 0.002, 0.01, 2'000'000'000);
  const std::vector<Detection> competing{detection(1, 1.89), detection(2, 4.36)};
  const auto fallback = associate({returning, recent}, competing);
  ASSERT_TRUE(fallback);
  EXPECT_EQ(fallback->detection_for_track[0], 1U);
  EXPECT_EQ(fallback->detection_for_track[1], 0U);
  returning.beyond_usable_age = true;
  const auto conflict = associate({returning, recent}, competing);
  ASSERT_TRUE(conflict);
  EXPECT_FALSE(conflict->detection_for_track[0]);
  EXPECT_EQ(conflict->detection_for_track[1], 0U);
  EXPECT_TRUE(conflict->ambiguous_tracks[0]);
  EXPECT_FALSE(conflict->ambiguous_detections[1]);
  const auto unambiguous_return = associate({returning}, {detection(3, 2.20)});
  ASSERT_TRUE(unambiguous_return);
  EXPECT_EQ(unambiguous_return->detection_for_track[0], 0U);

  auto coasting = candidate(113, 2.20, 0.02);
  coasting.last_observed = 600'000'000;
  auto weak = detection(2, 1.72, 0.015);
  weak.classification = Classification::unknown;
  const auto ordinary = associate({coasting}, {weak});
  ASSERT_TRUE(ordinary);
  EXPECT_EQ(ordinary->detection_for_track[0], 0U);
  coasting.coasting_potential_dynamic = true;
  const auto weak_return = associate({coasting}, {weak});
  ASSERT_TRUE(weak_return);
  EXPECT_TRUE(weak_return->candidates[0].statistical_gate);
  EXPECT_TRUE(weak_return->candidates[0].physical_gate);
  EXPECT_FALSE(weak_return->detection_for_track[0]);
  EXPECT_TRUE(weak_return->ambiguous_tracks[0]);
  EXPECT_TRUE(weak_return->ambiguous_detections[0]);
  auto supported = detection(2, 2.20, 0.015);
  supported.classification = Classification::unknown;
  const auto corroborated = associate({coasting}, {supported});
  ASSERT_TRUE(corroborated);
  EXPECT_EQ(corroborated->detection_for_track[0], 0U);

  auto uncertain = detection(1, 0.0, 10.0);
  uncertain.quality_flags = possible_merge | ego_cov_approx;
  const auto separated = associate({candidate(1, -0.1, 0.001), candidate(2, 0.1, 0.001)},
    {uncertain});
  ASSERT_TRUE(separated);
  EXPECT_FALSE(separated->ambiguous_detections[0]);
  EXPECT_EQ(separated->detection_for_track[0].has_value() +
    separated->detection_for_track[1].has_value(), 1);
}

}  // namespace
}  // namespace cmr::tracking
