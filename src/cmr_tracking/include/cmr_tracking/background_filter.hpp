#pragma once

#include <Eigen/Core>

#include <cstdint>
#include <optional>
#include <vector>

#include "cmr_tracking/clusterer.hpp"

namespace cmr::tracking {

constexpr std::size_t max_map_cells = 4 * 1024 * 1024;

enum class Classification : std::uint8_t { static_supported, potential_dynamic, unknown };

struct Grid {
  std::uint32_t width;
  std::uint32_t height;
  double resolution;
  Eigen::Vector2d origin;
  double origin_yaw;
  std::vector<std::int8_t> cells;
};

struct MapPoint {
  bool known{false};
  std::uint32_t boundary{0};
  double distance{0.0};
};

class StaticMap {
public:
  explicit StaticMap(Grid grid);
  double resolution() const noexcept {return grid_.resolution;}
  MapPoint inspect(const Eigen::Vector2d & point, double search_radius) const noexcept;

private:
  struct Occupied {
    Eigen::Vector2d center;
    std::uint32_t boundary;
  };

  void partition(std::size_t first, std::size_t end, int axis);
  void search(const Eigen::Vector2d & point, std::size_t first, std::size_t end,
    int axis, double & distance_squared, std::uint32_t & boundary) const noexcept;

  Grid grid_;
  Eigen::Matrix2d grid_from_map_;
  std::vector<Occupied> occupied_;
};

struct BackgroundParameters {
  double base_distance{0.10};
  double localization_bound{0.025};
  double extrinsic_bound{0.010};
  double range_sigma{0.010};
  double ambiguity_margin{0.06};
};

bool valid_parameters(const BackgroundParameters & parameters) noexcept;
Classification classify_background(const StaticMap & map, const Cluster & group,
  const std::vector<ProjectedBeam> & beams, const BackgroundParameters & parameters);

}  // namespace cmr::tracking
