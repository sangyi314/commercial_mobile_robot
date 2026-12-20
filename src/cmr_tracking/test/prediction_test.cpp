#include <gtest/gtest.h>

#include <limits>

#include "cmr_tracking/prediction.hpp"

namespace cmr::tracking {
namespace {

constexpr Nanoseconds second = 1'000'000'000;

Track confirmed_track()
{
  Track track;
  track.id = 7;
  track.lifecycle = Lifecycle::confirmed;
  track.filter.reference_time = 10 * second;
  track.last_observed = 10 * second - 100'000'000;
  track.filter.x << 1.0, 2.0, 0.5, -1.0;
  track.filter.covariance <<  2.0, 0.4,  0.2,  0.05,
                             0.4, 3.0, -0.1,  0.35,
                             0.2,-0.1,  0.7,  0.10,
                             0.05,0.35, 0.1,  1.1;
  return track;
}

TEST(P204, AnalyticPrediction)
{
  const Track given = confirmed_track();
  const double q = 0.5;
  const auto actual = predict_track(given, q);
  ASSERT_TRUE(actual);
  for (const auto & point : actual->points) {
    const double offset = point.offset * 1e-9;
    const Eigen::Vector2d expected(1.0 + 0.5 * offset, 2.0 - offset);
    Eigen::Matrix2d base, correlation, velocity;
    base << 2.0, 0.4, 0.4, 3.0;
    correlation << 0.4, -0.05, -0.05, 0.7;
    velocity << 0.7, 0.1, 0.1, 1.1;
    const Eigen::Matrix2d covariance = base + offset * correlation + offset * offset * velocity +
      (q * offset * offset * offset / 3.0) * Eigen::Matrix2d::Identity();
    EXPECT_TRUE(point.position.isApprox(expected, 1e-10));
    EXPECT_TRUE(point.covariance.isApprox(covariance, 1e-10));
  }
  EXPECT_TRUE(actual->points[4].position.isApprox(Eigen::Vector2d(2.0, 0.0), 1e-10));
  EXPECT_EQ(actual->points.front().offset, 0);
}

TEST(P204, UsesSnapshotOnce)
{
  auto track = confirmed_track();
  const auto original = track.filter;
  const auto later = CvKalmanFilter::predict(original, 0.25, 0.4);
  ASSERT_TRUE(later);
  track.filter = *later.value;
  track.lifecycle = Lifecycle::coasting;
  const auto snapshot = track;
  const auto actual = predict_track(track, 0.4);
  ASSERT_TRUE(actual);
  const auto & at_one = actual->points[2];
  const double offset = 1.25;
  EXPECT_TRUE(at_one.position.isApprox(Eigen::Vector2d(1.0 + 0.5 * offset, 2.0 - offset), 1e-10));
  EXPECT_DOUBLE_EQ(at_one.covariance(0, 0), 2.0 + .4 * offset + .7 * offset * offset +
    .4 * offset * offset * offset / 3.0);
  EXPECT_EQ(actual->observation_age, 350'000'000);
  EXPECT_EQ(track.last_observed, snapshot.last_observed);
  EXPECT_EQ(track.filter.reference_time, snapshot.filter.reference_time);
  EXPECT_EQ(track.filter.x, snapshot.filter.x);
  EXPECT_EQ(track.filter.covariance, snapshot.filter.covariance);
}

TEST(P204, InvalidInputs)
{
  auto track = confirmed_track();
  auto horizons = prediction_horizons;
  horizons[0] = -1;
  EXPECT_FALSE(predict_track(track, 0.4, horizons));
  horizons = prediction_horizons;
  horizons[3] = horizons[2];
  EXPECT_FALSE(predict_track(track, 0.4, horizons));
  horizons[3] = 1;
  EXPECT_FALSE(predict_track(track, 0.4, horizons));
  horizons = prediction_horizons;
  horizons.back() += 1;
  EXPECT_FALSE(predict_track(track, 0.4, horizons));
  EXPECT_FALSE(predict_track(track, std::numeric_limits<double>::quiet_NaN()));
  track.filter.covariance(0, 0) = -1;
  EXPECT_FALSE(predict_track(track, 0.4));
  track = confirmed_track();
  track.last_observed = track.filter.reference_time + 1;
  EXPECT_FALSE(predict_track(track, 0.4));
  track.filter.reference_time = std::numeric_limits<Nanoseconds>::max() - 1;
  track.last_observed = track.filter.reference_time;
  EXPECT_FALSE(predict_track(track, 0.4));
}

TEST(P204, AgeAndExpiry)
{
  auto track = confirmed_track();
  const auto ref = track.filter.reference_time;
  const auto initial = predict_track(track, 0.5);
  ASSERT_TRUE(initial);
  EXPECT_EQ(initial->valid_until, ref + 200'000'000);
  track.last_observed = ref - second + 1;
  track.lifecycle = Lifecycle::coasting;
  const auto boundary = predict_track(track, 0.5);
  ASSERT_TRUE(boundary);
  EXPECT_EQ(boundary->valid_until, ref + 1);
  EXPECT_EQ(boundary->observation_age, second - 1);
  --track.last_observed;
  EXPECT_FALSE(predict_track(track, 0.5));
  track.last_observed = ref;
  track.lifecycle = Lifecycle::tentative;
  EXPECT_FALSE(predict_track(track, 0.5));
}

}  // namespace
}  // namespace cmr::tracking
