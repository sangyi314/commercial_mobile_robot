#pragma once

#include "cmr_tracking/scan_geometry.hpp"

namespace cmr::tracking {

constexpr std::size_t max_detections = 128;
enum QualityFlag : std::uint32_t {
  partial_visibility = 1U << 0,
  possible_merge = 1U << 1,
  possible_split = 1U << 2,
  map_ambiguous = 1U << 3,
  ego_cov_approx = 1U << 4
};

struct ProjectedBeam {
  Beam sample;
  Eigen::Vector2d odom{Eigen::Vector2d::Zero()};
  Eigen::Vector2d map{Eigen::Vector2d::Zero()};
  Eigen::Vector2d odom_radial{Eigen::Vector2d::Zero()};
  Eigen::Vector2d odom_tangent{Eigen::Vector2d::Zero()};
};

struct ClusterParameters {
  double base_gap{0.08};
  double angular_gain{1.5};
  std::uint32_t max_object_points{200};
};

struct BeamSpan {
  std::uint32_t first;
  std::uint32_t last;
};

struct Cluster {
  // The first index can exceed the last after an intentional seam merge.
  BeamSpan beams;
  std::uint32_t size;
  std::uint32_t flags{0};

  std::size_t index(std::size_t offset, std::size_t scan_size) const noexcept;
};

struct ClusterResult {
  std::vector<Cluster> groups;
  std::vector<BeamSpan> below_minimum;
  std::uint32_t nonfinite_ranges{0};
  std::uint32_t outside_limits{0};
  std::uint32_t large_clusters{0};
  std::uint32_t candidate_count{0};
  bool over_capacity{false};
};

bool valid_parameters(const ClusterParameters & parameters) noexcept;

class Clusterer {
public:
  explicit Clusterer(ClusterParameters parameters);
  double jump_threshold(double first_range, double second_range, double angle_gap) const noexcept;
  ClusterResult cluster(
    const std::vector<ProjectedBeam> & beams, double angle_increment, double seam_angle) const;

private:
  ClusterParameters parameters_;
};

}  // namespace cmr::tracking
