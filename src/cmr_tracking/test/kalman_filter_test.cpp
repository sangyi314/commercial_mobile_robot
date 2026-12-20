#include "cmr_tracking/cv_kalman_filter.hpp"

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <random>

namespace cmr::tracking {
namespace {

constexpr double tolerance = 1e-10;

template<class Actual, class Expected>
void expect_matrix(
  const Eigen::MatrixBase<Actual> & actual, const Eigen::MatrixBase<Expected> & expected)
{
  const double scale = std::max(1.0, expected.cwiseAbs().maxCoeff());
  EXPECT_LE((actual - expected).cwiseAbs().maxCoeff() / scale, tolerance);
}

Eigen::Vector2d white_noise(std::mt19937 & rng, std::normal_distribution<double> & normal)
{
  const double first = normal(rng);
  return {first, normal(rng)};
}

TEST(P203, KfHandCalculation)
{
  Eigen::Matrix4d expected_covariance = (2.0 / 3.0) * Eigen::Matrix4d::Identity();
  expected_covariance.topRightCorner<2, 2>().diagonal().setConstant(1.0 / 3.0);
  expected_covariance.bottomLeftCorner<2, 2>().diagonal().setConstant(1.0 / 3.0);
  KalmanGain expected_gain;
  expected_gain.topRows<2>() = (2.0 / 3.0) * Eigen::Matrix2d::Identity();
  expected_gain.bottomRows<2>() = (1.0 / 3.0) * Eigen::Matrix2d::Identity();
  Eigen::Matrix4d prior = Eigen::Matrix4d::Identity();
  prior.topLeftCorner<2, 2>().diagonal().setConstant(2.0);
  prior.topRightCorner<2, 2>().setIdentity();
  prior.bottomLeftCorner<2, 2>().setIdentity();

  for (const auto [angle, scale] : std::array<std::pair<double, double>, 5>{
      {{0.0, 1.0}, {0.7, 1.0}, {1.57, 0.1}, {-0.8, 2.5}, {0.0, 100.0}}})
  {
    const Eigen::Matrix2d transform = scale * Eigen::Rotation2Dd(angle).toRotationMatrix();
    Eigen::Matrix4d coordinates = Eigen::Matrix4d::Zero();
    coordinates.topLeftCorner<2, 2>() = transform;
    coordinates.bottomRightCorner<2, 2>() = transform;
    const FilterState initial{
      coordinates * Eigen::Vector4d(0, 0, 1, 0),
      scale * scale * Eigen::Matrix4d::Identity(), 7};
    const PositionMeasurement observation{
      transform * Eigen::Vector2d(2, 0), scale * scale * Eigen::Matrix2d::Identity()};
    const auto prediction = CvKalmanFilter::predict(initial, 1.0, 0.0);
    ASSERT_TRUE(prediction);
    EXPECT_EQ(prediction.value->reference_time, 1'000'000'007);
    expect_matrix(prediction.value->x, coordinates * Eigen::Vector4d(1, 0, 1, 0));
    expect_matrix(prediction.value->covariance, scale * scale * prior);
    const auto result = CvKalmanFilter::correct(*prediction.value, observation);
    ASSERT_TRUE(result);
    const auto & update = *result.value;
    expect_matrix(update.innovation.residual, transform * Eigen::Vector2d(1, 0));
    expect_matrix(update.innovation.covariance, 3.0 * observation.covariance);
    expect_matrix(update.gain, expected_gain);
    expect_matrix(update.state.x, coordinates * Eigen::Vector4d(5.0 / 3.0, 0, 4.0 / 3.0, 0));
    expect_matrix(update.state.covariance, scale * scale * expected_covariance);
    EXPECT_NEAR(update.innovation.nis, 1.0 / 3.0, tolerance);
    EXPECT_EQ(update.state.reference_time, prediction.value->reference_time);
  }
}

TEST(P203, ContinuousQ)
{
  for (double dt : {0.01, 0.1, 1.0}) {
    for (double density : {0.0, 0.5}) {
      const auto model = CvKalmanFilter::discretize(dt, density);
      ASSERT_TRUE(model);
      // Two-point Gauss integration evaluates the quadratic kernel exactly.
      Eigen::Matrix4d integrated = Eigen::Matrix4d::Zero();
      for (double point : {-1.0, 1.0}) {
        Eigen::Matrix<double, 4, 2> impulse;
        impulse.topRows<2>() =
          (0.5 * dt * (1.0 + point / std::sqrt(3.0))) * Eigen::Matrix2d::Identity();
        impulse.bottomRows<2>().setIdentity();
        integrated += (0.5 * dt * density) * impulse * impulse.transpose();
      }
      expect_matrix(model.value->process_noise, integrated);
      expect_matrix(model.value->transition * Eigen::Vector4d(1, 2, 3, 4),
        Eigen::Vector4d(1 + 3 * dt, 2 + 4 * dt, 3, 4));
    }
  }
  const auto unit_step = CvKalmanFilter::discretize(1.0, 0.5);
  ASSERT_TRUE(unit_step);
  EXPECT_GT(std::abs(unit_step.value->process_noise(0, 0) - 0.5 / 4.0), 0.01);
  const FilterState state{Eigen::Vector4d(1, 2, 3, 4), Eigen::Matrix4d::Identity(), 99};
  const auto zero = CvKalmanFilter::predict(state, 0.0, 0.5);
  ASSERT_TRUE(zero);
  EXPECT_EQ(zero.value->x, state.x);
  EXPECT_EQ(zero.value->covariance, state.covariance);
  EXPECT_EQ(zero.value->reference_time, state.reference_time);
}

TEST(P203, Semigroup)
{
  for (const auto [a, b] : std::array<std::pair<double, double>, 5>{
      {{0.0, 0.0}, {0.0, 0.4}, {0.01, 0.5}, {0.3, 0.2}, {1.0, 1.5}}})
  {
    for (double density : {0.0, 0.5, 2.0}) {
      const auto first = CvKalmanFilter::discretize(a, density);
      const auto second = CvKalmanFilter::discretize(b, density);
      const auto single = CvKalmanFilter::discretize(a + b, density);
      ASSERT_TRUE(first && second && single);
      expect_matrix(single.value->transition, second.value->transition * first.value->transition);
      expect_matrix(single.value->process_noise,
        second.value->transition * first.value->process_noise *
        second.value->transition.transpose() + second.value->process_noise);
    }
  }
}

TEST(P203, CovariancePSD)
{
  double least_normalized_eigenvalue = 1.0;
  for (unsigned seed = 0; seed < 30; ++seed) {
    std::mt19937 rng(seed);
    std::uniform_int_distribution<int> period_ms(1, 500);
    std::uniform_real_distribution<double> amplitude(0.01, 1.2);
    std::normal_distribution<double> normal;
    FilterState state{Eigen::Vector4d::Zero(), Eigen::Matrix4d::Identity(), 0};
    for (int step = 0; step < 10'000; ++step) {
      const auto prediction = CvKalmanFilter::predict(
        state, period_ms(rng) / 1'000.0, 0.5);
      ASSERT_TRUE(prediction) << seed << '/' << step;
      Eigen::Matrix2d root;
      root << amplitude(rng), 0.0, 0.2, amplitude(rng);
      const PositionMeasurement observation{
        prediction.value->x.head<2>() + root * white_noise(rng, normal), root * root.transpose()};
      const auto result = CvKalmanFilter::correct(*prediction.value, observation);
      ASSERT_TRUE(result) << seed << '/' << step;
      state = result.value->state;
      ASSERT_TRUE(state.x.allFinite() && state.covariance.allFinite());
      ASSERT_TRUE(state.covariance == state.covariance.transpose());
      const Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> eig(
        state.covariance, Eigen::EigenvaluesOnly);
      ASSERT_EQ(eig.info(), Eigen::Success);
      least_normalized_eigenvalue = std::min(least_normalized_eigenvalue,
        eig.eigenvalues().minCoeff() / eig.eigenvalues().maxCoeff());
      ASSERT_GE(least_normalized_eigenvalue, -tolerance);
    }
  }
  std::cout << "steps=300000 min_normalized_eigenvalue=" << least_normalized_eigenvalue << '\n';
}

TEST(P203, NumericalFailure)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double largest = std::numeric_limits<double>::max();
  const FilterState state{Eigen::Vector4d(1, 2, 3, 4), Eigen::Matrix4d::Identity(), 123};
  EXPECT_EQ(CvKalmanFilter::predict(state, -0.01, 0.5).error, KalmanError::invalid_time);
  EXPECT_EQ(CvKalmanFilter::predict(state, nan, 0.5).error, KalmanError::invalid_time);
  EXPECT_EQ(CvKalmanFilter::predict(state, 1e10, 0.0).error, KalmanError::invalid_time);
  EXPECT_EQ(CvKalmanFilter::predict(state, 2.0, largest).error, KalmanError::numerical_error);
  EXPECT_EQ(CvKalmanFilter::predict(state, 0.1, -0.1).error, KalmanError::invalid_process_noise);
  FilterState invalid = state;
  invalid.covariance(3, 3) = -0.5;
  EXPECT_EQ(CvKalmanFilter::predict(invalid, 0.1, 0.5).error, KalmanError::invalid_state);
  invalid = state;
  invalid.covariance(0, 2) = 0.02;
  EXPECT_EQ(CvKalmanFilter::predict(invalid, 0.1, 0.5).error, KalmanError::invalid_state);
  PositionMeasurement observation{Eigen::Vector2d::Zero(), Eigen::Matrix2d::Identity()};
  for (double variance : {-1.0, 0.0, nan, 1e-13}) {
    observation.covariance(0, 0) = variance;
    EXPECT_EQ(CvKalmanFilter::correct(state, observation).error, KalmanError::invalid_measurement);
  }
  observation.covariance.setIdentity();
  invalid = state;
  invalid.covariance(0, 0) = 1e14;
  EXPECT_EQ(CvKalmanFilter::correct(invalid, observation).error,
    KalmanError::invalid_innovation_covariance);
  observation.position(0) = largest;
  EXPECT_EQ(CvKalmanFilter::correct(state, observation).error, KalmanError::numerical_error);
  EXPECT_EQ(state.x, Eigen::Vector4d(1, 2, 3, 4));
  EXPECT_EQ(state.covariance, Eigen::Matrix4d::Identity());
  EXPECT_EQ(state.reference_time, 123);
}

TEST(P203, NISKnownModel)
{
  constexpr double density = 0.5;
  constexpr double period = 0.2;
  constexpr double observation_sigma = 0.15;
  double sum = 0.0;
  for (unsigned seed = 0; seed < 1'000; ++seed) {
    std::mt19937 rng(seed);
    std::normal_distribution<double> normal;
    Eigen::Vector4d truth;
    truth.head<2>() = white_noise(rng, normal);
    truth.tail<2>() = white_noise(rng, normal);
    FilterState state{Eigen::Vector4d::Zero(), Eigen::Matrix4d::Identity(), 0};
    for (int step = 1; step <= 5; ++step) {
      const Eigen::Vector2d velocity_noise = std::sqrt(density * period) * white_noise(rng, normal);
      const Eigen::Vector2d independent = white_noise(rng, normal);
      truth.head<2>() += period * (truth.tail<2>() + 0.5 * velocity_noise +
        std::sqrt(density * period / 12.0) * independent);
      truth.tail<2>() += velocity_noise;
      const PositionMeasurement observation{
        truth.head<2>() + observation_sigma * white_noise(rng, normal),
        observation_sigma * observation_sigma * Eigen::Matrix2d::Identity()};
      const auto prediction = CvKalmanFilter::predict(state, period, density);
      ASSERT_TRUE(prediction);
      const auto result = CvKalmanFilter::correct(*prediction.value, observation);
      ASSERT_TRUE(result);
      state = result.value->state;
      if (step == 5) {
        sum += result.value->innovation.nis;
      }
    }
  }
  // scipy.stats.chi2.ppf([.005,.995], 2000)
  std::cout << "trials=1000 step=5 nis_sum=" << sum
            << " chi2_99pct=[1840.84809233,2166.66430039]\n";
  EXPECT_GE(sum, 1840.84809233);
  EXPECT_LE(sum, 2166.66430039);
}

}  // namespace
}  // namespace cmr::tracking
