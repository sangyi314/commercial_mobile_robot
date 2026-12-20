#include "cmr_tracking/cv_kalman_filter.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>

namespace cmr::tracking {
namespace {

constexpr double relative_tolerance = 1e-10;
constexpr double condition_limit = 1e12;

template<int Size>
struct SymmetricCovariance {
  Eigen::Matrix<double, Size, Size> normalized;
  double scale;
};

template<int Size>
std::optional<SymmetricCovariance<Size>> symmetric_covariance(
  const Eigen::Matrix<double, Size, Size> & covariance)
{
  // Position and speed are normalized by 1 m and 1 m/s respectively.
  if (!covariance.allFinite()) {
    return std::nullopt;
  }
  const double scale = covariance.cwiseAbs().maxCoeff();
  if (scale == 0.0) {
    return SymmetricCovariance<Size>{covariance, scale};
  }
  const Eigen::Matrix<double, Size, Size> normalized = covariance / scale;
  if (!normalized.allFinite() ||
    (normalized - normalized.transpose()).cwiseAbs().maxCoeff() > relative_tolerance)
  {
    return std::nullopt;
  }
  return SymmetricCovariance<Size>{0.5 * (normalized + normalized.transpose()), scale};
}

template<int Size>
Eigen::Matrix<double, Size, Size> symmetrized(
  const Eigen::Matrix<double, Size, Size> & covariance)
{
  return 0.5 * covariance + 0.5 * covariance.transpose();
}

bool positive_semidefinite(const Eigen::Matrix4d & covariance)
{
  const auto symmetric = symmetric_covariance(covariance);
  if (!symmetric) {
    return false;
  }
  if (symmetric->scale == 0.0) {
    return true;
  }
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> eig(
    symmetric->normalized, Eigen::EigenvaluesOnly);
  if (eig.info() != Eigen::Success || !eig.eigenvalues().allFinite()) {
    return false;
  }
  return eig.eigenvalues().minCoeff() >=
         -relative_tolerance * eig.eigenvalues().cwiseAbs().maxCoeff();
}

class PositionSolve {
public:
  bool factor(const Eigen::Matrix2d & covariance)
  {
    const auto symmetric = symmetric_covariance(covariance);
    if (!symmetric || symmetric->scale == 0.0) {
      return false;
    }
    matrix_ = symmetric->normalized;
    scale_ = symmetric->scale;
    llt_.compute(matrix_);
    if (llt_.info() != Eigen::Success) {
      return false;
    }
    const Eigen::Vector2d diagonal = llt_.matrixLLT().diagonal();
    const double largest = 0.5 * (matrix_.trace() +
      std::hypot(matrix_(0, 0) - matrix_(1, 1), 2.0 * matrix_(1, 0)));
    const double root_determinant = diagonal.prod();
    // sqrt(condition) = lambda_max / sqrt(det). The factor retains the
    // smaller eigenvalue even when trace minus the discriminant cancels.
    return diagonal.allFinite() && diagonal.minCoeff() > 0.0 &&
           largest > 0.0 && largest <= std::sqrt(condition_limit) * root_determinant;
  }

  template<int Cols>
  std::optional<Eigen::Matrix<double, 2, Cols>> solve(
    const Eigen::Matrix<double, 2, Cols> & rhs) const
  {
    using Matrix = Eigen::Matrix<double, 2, Cols>;
    Matrix solution;
    for (Eigen::Index column = 0; column < Cols; ++column) {
      const double rhs_scale = rhs.col(column).cwiseAbs().maxCoeff();
      if (rhs_scale == 0.0) {
        solution.col(column).setZero();
        continue;
      }
      const Eigen::Vector2d normalized = rhs.col(column) / rhs_scale;
      const Eigen::Vector2d value = llt_.solve(normalized);
      if (!value.allFinite() ||
        (matrix_ * value - normalized).cwiseAbs().maxCoeff() > relative_tolerance)
      {
        return std::nullopt;
      }
      solution.col(column) = value * (rhs_scale / scale_);
    }
    if (!solution.allFinite()) {
      return std::nullopt;
    }
    return solution;
  }

  double log_determinant() const
  {
    return 2.0 * (std::log(scale_) + llt_.matrixLLT().diagonal().array().log().sum());
  }

private:
  Eigen::Matrix2d matrix_;
  double scale_{0.0};
  Eigen::LLT<Eigen::Matrix2d> llt_;
};

KalmanResult<Innovation> prepare_innovation(
  const FilterState & predicted, const PositionMeasurement & measurement, PositionSolve & solve)
{
  if (!CvKalmanFilter::valid_state(predicted)) {
    return {KalmanError::invalid_state, std::nullopt};
  }
  if (!CvKalmanFilter::valid_measurement(measurement)) {
    return {KalmanError::invalid_measurement, std::nullopt};
  }
  const Eigen::Vector2d residual = measurement.position - predicted.x.head<2>();
  const Eigen::Matrix2d covariance = symmetrized<2>(predicted.covariance.topLeftCorner<2, 2>()) +
    symmetrized<2>(measurement.covariance);
  if (!residual.allFinite() || !covariance.allFinite()) {
    return {KalmanError::numerical_error, std::nullopt};
  }
  if (!solve.factor(covariance)) {
    return {KalmanError::invalid_innovation_covariance, std::nullopt};
  }
  const auto weighted_residual = solve.solve(residual);
  if (!weighted_residual) {
    return {KalmanError::solve_failed, std::nullopt};
  }
  const double nis = residual.dot(*weighted_residual);
  const double log_determinant = solve.log_determinant();
  if (!std::isfinite(nis) || nis < 0.0 || !std::isfinite(log_determinant)) {
    return {KalmanError::numerical_error, std::nullopt};
  }
  return {KalmanError::none, Innovation{residual, covariance, nis, log_determinant}};
}

}  // namespace

PositionMatrix CvKalmanFilter::measurement_matrix()
{
  PositionMatrix matrix = PositionMatrix::Zero();
  matrix.leftCols<2>().setIdentity();
  return matrix;
}

bool CvKalmanFilter::valid_state(const FilterState & state)
{
  return state.reference_time >= 0 && state.x.allFinite() &&
         positive_semidefinite(state.covariance);
}

bool CvKalmanFilter::valid_measurement(const PositionMeasurement & measurement)
{
  PositionSolve solve;
  return measurement.position.allFinite() && solve.factor(measurement.covariance);
}

KalmanResult<CvMotion> CvKalmanFilter::discretize(double dt, double acceleration_density)
{
  if (!std::isfinite(dt) || dt < 0.0) {
    return {KalmanError::invalid_time, std::nullopt};
  }
  if (!std::isfinite(acceleration_density) || acceleration_density < 0.0) {
    return {KalmanError::invalid_process_noise, std::nullopt};
  }

  CvMotion motion{Eigen::Matrix4d::Identity(), Eigen::Matrix4d::Zero()};
  motion.transition.topRightCorner<2, 2>().diagonal().setConstant(dt);
  const double speed = acceleration_density * dt;
  const double cross = speed * (dt / 2.0);
  const double position = cross * (dt * (2.0 / 3.0));
  if (!std::isfinite(position) || !std::isfinite(cross) || !std::isfinite(speed)) {
    return {KalmanError::numerical_error, std::nullopt};
  }
  motion.process_noise.topLeftCorner<2, 2>().diagonal().setConstant(position);
  motion.process_noise.topRightCorner<2, 2>().diagonal().setConstant(cross);
  motion.process_noise.bottomLeftCorner<2, 2>().diagonal().setConstant(cross);
  motion.process_noise.bottomRightCorner<2, 2>().diagonal().setConstant(speed);
  return {KalmanError::none, motion};
}

KalmanResult<FilterState> CvKalmanFilter::predict(
  const FilterState & state, double dt, double acceleration_density)
{
  const auto motion = discretize(dt, acceleration_density);
  if (!motion) {
    return {motion.error, std::nullopt};
  }
  if (!valid_state(state)) {
    return {KalmanError::invalid_state, std::nullopt};
  }
  const long double delta_ns = std::round(static_cast<long double>(dt) * 1'000'000'000.0L);
  if (delta_ns >= std::ldexp(1.0L, 63)) {
    return {KalmanError::invalid_time, std::nullopt};
  }
  const auto stamp = checked_add(state.reference_time, static_cast<Nanoseconds>(delta_ns));
  if (!stamp) {
    return {KalmanError::invalid_time, std::nullopt};
  }
  if (dt == 0.0) {
    return {KalmanError::none, state};
  }

  const Eigen::Matrix4d predicted =
    motion.value->transition * symmetrized(state.covariance) *
    motion.value->transition.transpose() + motion.value->process_noise;
  FilterState result{
    motion.value->transition * state.x, symmetrized(predicted), *stamp};
  if (!valid_state(result)) {
    return {KalmanError::numerical_error, std::nullopt};
  }
  return {KalmanError::none, result};
}

KalmanResult<Innovation> CvKalmanFilter::innovation(
  const FilterState & predicted, const PositionMeasurement & measurement)
{
  PositionSolve solve;
  return prepare_innovation(predicted, measurement, solve);
}

KalmanResult<UpdateResult> CvKalmanFilter::correct(
  const FilterState & predicted, const PositionMeasurement & measurement)
{
  PositionSolve solve;
  const auto terms = prepare_innovation(predicted, measurement, solve);
  if (!terms) {
    return {terms.error, std::nullopt};
  }
  const Eigen::Matrix4d prior = symmetrized(predicted.covariance);
  const PositionMatrix rhs = prior.topRows<2>();
  const auto transpose_gain = solve.solve(rhs);
  if (!transpose_gain) {
    return {KalmanError::solve_failed, std::nullopt};
  }
  const KalmanGain gain = transpose_gain->transpose();
  const Eigen::Matrix4d projection = Eigen::Matrix4d::Identity() - gain * measurement_matrix();
  const Eigen::Matrix4d joseph = projection * prior * projection.transpose() +
    gain * symmetrized(measurement.covariance) * gain.transpose();
  FilterState posterior{
    predicted.x + gain * terms.value->residual, symmetrized(joseph), predicted.reference_time};
  if (!valid_state(posterior)) {
    return {KalmanError::numerical_error, std::nullopt};
  }
  return {KalmanError::none, UpdateResult{posterior, *terms.value, gain}};
}

}  // namespace cmr::tracking
