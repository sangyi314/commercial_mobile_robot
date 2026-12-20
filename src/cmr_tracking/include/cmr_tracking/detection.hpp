#pragma once

#include <Eigen/Core>

#include <optional>
#include <vector>

#include "cmr_tracking/background_filter.hpp"

namespace cmr::tracking {

// Projecting a rigid transform's laser-plane columns into XY also supports
// calibrated nonzero roll/pitch without treating them as yaw.
struct BeamTransform {
  Eigen::Matrix2d odom_from_scan{Eigen::Matrix2d::Identity()};
  Eigen::Vector2d odom_offset{Eigen::Vector2d::Zero()};
  Eigen::Matrix2d map_from_odom{Eigen::Matrix2d::Identity()};
  Eigen::Vector2d map_offset{Eigen::Vector2d::Zero()};
};

struct EgoCovariance {
  Eigen::Vector2d center;
  Eigen::Matrix3d xy_yaw;
  bool approximate;
};

struct NoiseModel {
  double range_sigma{0.010};
  double angle_sigma{0.005};
  double occlusion_sigma{0.080};
  double floor_sigma{0.030};
};

struct Detection {
  std::uint32_t id;
  Eigen::Vector2d centroid;
  Eigen::Vector2d extent_min;
  Eigen::Vector2d extent_max;
  Eigen::Matrix2d covariance;
  std::uint32_t point_count;
  BeamSpan beams;
  Classification classification;
  std::uint32_t quality_flags;
};

enum class DetectionStatus { valid, degraded, capacity, invalid_covariance, numerical_error };

struct DetectionResult {
  DetectionStatus status{DetectionStatus::valid};
  ClusterResult clustering;
  std::vector<BeamSpan> numerical_failures;
  std::vector<Detection> detections;
};

bool valid_parameters(const NoiseModel & model) noexcept;
ProjectedBeam transform_beam(const Beam & beam, const BeamTransform & transform);
std::optional<Detection> make_detection(std::uint32_t id, const Cluster & cluster,
  const std::vector<ProjectedBeam> & beams, Classification background,
  const EgoCovariance & ego, const NoiseModel & noise);

class Detector {
public:
  Detector(ClusterParameters clustering, BackgroundParameters background, NoiseModel noise);
  DetectionResult detect(const std::vector<ProjectedBeam> & beams, double angle_increment,
    double seam_angle, const StaticMap * map, const EgoCovariance & ego) const;

private:
  Clusterer clusterer_;
  BackgroundParameters background_;
  NoiseModel noise_;
};

}  // namespace cmr::tracking
