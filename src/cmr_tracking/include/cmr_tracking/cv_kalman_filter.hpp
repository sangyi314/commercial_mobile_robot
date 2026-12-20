#pragma once

#include <Eigen/Core>

#include <optional>

#include "cmr_tracking/time_contract.hpp"

namespace cmr::tracking {

using PositionMatrix = Eigen::Matrix<double, 2, 4>;
using KalmanGain = Eigen::Matrix<double, 4, 2>;

struct FilterState {
  Eigen::Vector4d x{Eigen::Vector4d::Zero()};
  Eigen::Matrix4d covariance{Eigen::Matrix4d::Zero()};
  Nanoseconds reference_time{0};
};

struct PositionMeasurement {
  Eigen::Vector2d position;
  Eigen::Matrix2d covariance;
};

struct CvMotion {
  Eigen::Matrix4d transition;
  Eigen::Matrix4d process_noise;
};

struct Innovation {
  Eigen::Vector2d residual;
  Eigen::Matrix2d covariance;
  double nis;
  double log_determinant;
};

struct UpdateResult {
  FilterState state;
  Innovation innovation;
  KalmanGain gain;
};

enum class KalmanError {
  none,
  invalid_time,
  invalid_process_noise,
  invalid_state,
  invalid_measurement,
  invalid_innovation_covariance,
  solve_failed,
  numerical_error
};

template<class T>
struct KalmanResult {
  KalmanError error;
  std::optional<T> value;

  explicit operator bool() const noexcept {return value.has_value();}
};

class CvKalmanFilter {
public:
  // dt is in seconds and acceleration_density is in m²/s³.
  static KalmanResult<CvMotion> discretize(double dt, double acceleration_density);
  static PositionMatrix measurement_matrix();
  static bool valid_state(const FilterState & state);
  static bool valid_measurement(const PositionMeasurement & measurement);

  static KalmanResult<FilterState> predict(
    const FilterState & state, double dt, double acceleration_density);
  static KalmanResult<Innovation> innovation(
    const FilterState & predicted, const PositionMeasurement & measurement);
  static KalmanResult<UpdateResult> correct(
    const FilterState & predicted, const PositionMeasurement & measurement);
};

}  // namespace cmr::tracking
