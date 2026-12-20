#include "cmr_tracking/detection.hpp"

#include "cmr_tracking/covariance.hpp"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace cmr::tracking {
namespace {

Eigen::Vector2d perpendicular(const Eigen::Vector2d & point)
{
  return {-point.y(), point.x()};
}

}  // namespace

bool valid_parameters(const NoiseModel & n) noexcept
{
  return std::isfinite(n.range_sigma) && n.range_sigma > 0.0 &&
         std::isfinite(n.angle_sigma) && n.angle_sigma > 0.0 &&
         std::isfinite(n.occlusion_sigma) && n.occlusion_sigma >= 0.0 &&
         std::isfinite(n.floor_sigma) && n.floor_sigma > 0.0;
}

ProjectedBeam transform_beam(const Beam & beam, const BeamTransform & transform)
{
  ProjectedBeam point{beam};
  if (beam.validity == RangeStatus::valid) {
    point.odom_radial = transform.odom_from_scan * beam.radial;
    point.odom_tangent = transform.odom_from_scan * perpendicular(beam.radial);
    point.odom = transform.odom_offset + beam.range * point.odom_radial;
    point.map = transform.map_offset + transform.map_from_odom * point.odom;
  }
  return point;
}

std::optional<Detection> make_detection(std::uint32_t id, const Cluster & cluster,
  const std::vector<ProjectedBeam> & beams, Classification background,
  const EgoCovariance & ego, const NoiseModel & noise)
{
  if (cluster.size == 0 || cluster.size > beams.size() || cluster.beams.first >= beams.size() ||
    cluster.index(cluster.size - 1, beams.size()) != cluster.beams.last)
  {
    return std::nullopt;
  }
  const auto & first = beams[cluster.beams.first].odom;
  Detection out{id, Eigen::Vector2d::Zero(), first, first, Eigen::Matrix2d::Zero(),
    cluster.size, cluster.beams, background, cluster.flags};
  for (std::size_t i = 0; i < cluster.size; ++i) {
    const auto & point = beams[cluster.index(i, beams.size())];
    out.centroid += point.odom;
    out.extent_min = out.extent_min.cwiseMin(point.odom);
    out.extent_max = out.extent_max.cwiseMax(point.odom);

    // The range and angular Jacobian columns have already been rotated by
    // the transform for this particular beam.
    const Eigen::Vector2d range_column = noise.range_sigma * point.odom_radial;
    const Eigen::Vector2d angle_column = noise.angle_sigma * point.sample.range * point.odom_tangent;
    out.covariance += range_column * range_column.transpose() +
      angle_column * angle_column.transpose();
  }
  const double count = cluster.size;
  out.centroid /= count;
  out.covariance /= count * count;

  Eigen::Matrix2d shape = Eigen::Matrix2d::Zero();
  for (std::size_t i = 0; i < cluster.size; ++i) {
    const Eigen::Vector2d delta = beams[cluster.index(i, beams.size())].odom - out.centroid;
    shape += delta * delta.transpose();
  }
  if (cluster.size > 1) {
    shape /= count - 1.0;
    out.covariance += shape / std::min(3.0, count);
  }
  if ((cluster.flags & partial_visibility) != 0) {
    out.covariance += 0.25 * shape;
    out.covariance.diagonal().array() += noise.occlusion_sigma * noise.occlusion_sigma;
  }

  // A single ego perturbation displaces the whole cluster. Its Jacobian is
  // evaluated at the centroid relative to the reference-time robot origin.
  Eigen::Matrix<double, 2, 3> jacobian;
  jacobian.leftCols<2>().setIdentity();
  jacobian.col(2) = perpendicular(out.centroid - ego.center);
  out.covariance += jacobian * ego.xy_yaw * jacobian.transpose();
  out.covariance.diagonal().array() += noise.floor_sigma * noise.floor_sigma;
  out.covariance = (0.5 * out.covariance + 0.5 * out.covariance.transpose()).eval();
  if (!out.centroid.allFinite() || !out.covariance.allFinite()) {
    return std::nullopt;
  }
  const double scale = out.covariance.cwiseAbs().maxCoeff();
  if (scale <= 0.0) {
    return std::nullopt;
  }
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> spectrum(
    out.covariance / scale, Eigen::EigenvaluesOnly);
  const auto eigenvalues = spectrum.eigenvalues();
  if (spectrum.info() != Eigen::Success || eigenvalues[0] <= 0.0 ||
    eigenvalues[0] < eigenvalues[1] * 1e-12)
  {
    return std::nullopt;
  }
  if (ego.approximate) {
    out.quality_flags |= ego_cov_approx;
  }
  if (background == Classification::unknown) {
    out.quality_flags |= map_ambiguous;
  }
  return out;
}

Detector::Detector(ClusterParameters clustering, BackgroundParameters background, NoiseModel noise)
: clusterer_(clustering), background_(background), noise_(noise)
{
  if (!valid_parameters(background) || !valid_parameters(noise)) {
    throw std::invalid_argument("invalid detection parameters");
  }
}

DetectionResult Detector::detect(const std::vector<ProjectedBeam> & beams, double angle_increment,
  double seam_angle, const StaticMap * map, const EgoCovariance & ego) const
{
  DetectionResult result;
  if (!ego.center.allFinite() || covariance_status(ego.xy_yaw) != CovarianceStatus::available) {
    result.status = DetectionStatus::invalid_covariance;
    return result;
  }
  for (const auto & point : beams) {
    if (point.sample.validity == RangeStatus::valid &&
      (!point.odom.allFinite() || !point.map.allFinite() ||
      !point.odom_radial.allFinite() || !point.odom_tangent.allFinite()))
    {
      result.status = DetectionStatus::numerical_error;
      return result;
    }
  }
  result.clustering = clusterer_.cluster(beams, angle_increment, seam_angle);
  if (result.clustering.over_capacity) {
    result.status = DetectionStatus::capacity;
    return result;
  }
  result.detections.reserve(result.clustering.groups.size());
  for (const auto & cluster : result.clustering.groups) {
    const auto classification = map ? classify_background(*map, cluster, beams, background_) :
      Classification::unknown;
    auto detection = make_detection(result.detections.size() + 1, cluster,
      beams, classification, ego, noise_);
    if (!detection) {
      result.numerical_failures.push_back(cluster.beams);
      continue;
    }
    result.detections.push_back(*detection);
  }
  if (!result.numerical_failures.empty()) {
    result.status = result.detections.empty() ? DetectionStatus::numerical_error :
      DetectionStatus::degraded;
  }
  return result;
}

}  // namespace cmr::tracking
