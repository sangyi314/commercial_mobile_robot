#include "cmr_tracking/background_filter.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <utility>

namespace cmr::tracking {
namespace {

constexpr std::int8_t occupied_threshold = 65;

}  // namespace

StaticMap::StaticMap(Grid grid)
: grid_(std::move(grid))
{
  const std::size_t width = grid_.width;
  const std::size_t height = grid_.height;
  if (width == 0 || height == 0 || height > max_map_cells / width ||
    grid_.cells.size() != width * height || !std::isfinite(grid_.resolution) ||
    grid_.resolution <= 0.0 || !std::isfinite(width * grid_.resolution) ||
    !std::isfinite(height * grid_.resolution) || !grid_.origin.allFinite() ||
    !std::isfinite(grid_.origin_yaw) ||
    std::any_of(grid_.cells.begin(), grid_.cells.end(), [](int v) {return v < -1 || v > 100;}))
  {
    throw std::invalid_argument("invalid static occupancy grid");
  }
  grid_from_map_ = Eigen::Rotation2Dd(-grid_.origin_yaw).toRotationMatrix();

  // Four-connected components label contiguous occupied surfaces, including
  // their interior. A gap between surfaces must never be filled by the field.
  std::vector<std::uint32_t> labels(grid_.cells.size(), 0);
  std::vector<std::size_t> pending;
  std::uint32_t label = 0;
  for (std::size_t i = 0; i < grid_.cells.size(); ++i) {
    if (grid_.cells[i] < occupied_threshold || labels[i] != 0) {
      continue;
    }
    labels[i] = ++label;
    pending.push_back(i);
    while (!pending.empty()) {
      const std::size_t cell = pending.back();
      pending.pop_back();
      const std::size_t x = cell % width;
      const std::size_t y = cell / width;
      const auto enqueue = [&](std::size_t next) {
        if (labels[next] == 0 && grid_.cells[next] >= occupied_threshold) {
          labels[next] = label;
          pending.push_back(next);
        }
      };
      if (x != 0) {enqueue(cell - 1);}
      if (x + 1 < width) {enqueue(cell + 1);}
      if (y != 0) {enqueue(cell - width);}
      if (y + 1 < height) {enqueue(cell + width);}
      occupied_.push_back({grid_.resolution * Eigen::Vector2d(x + 0.5, y + 0.5), label});
    }
  }
  partition(0, occupied_.size(), 0);
}

void StaticMap::partition(std::size_t first, std::size_t end, int axis)
{
  if (end - first < 2) {
    return;
  }
  const auto split = first + (end - first) / 2;
  std::nth_element(occupied_.begin() + first, occupied_.begin() + split, occupied_.begin() + end,
    [axis](const Occupied & a, const Occupied & b) {
      return a.center[axis] < b.center[axis] ||
             (a.center[axis] == b.center[axis] && a.center[1 - axis] < b.center[1 - axis]);
    });
  partition(first, split, 1 - axis);
  partition(split + 1, end, 1 - axis);
}

void StaticMap::search(const Eigen::Vector2d & point, std::size_t first, std::size_t end,
  int axis, double & best, std::uint32_t & boundary) const noexcept
{
  if (first == end) {
    return;
  }
  const auto split = first + (end - first) / 2;
  const auto & cell = occupied_[split];
  const double distance = (cell.center - point).squaredNorm();
  if (distance < best || (distance == best && (boundary == 0 || cell.boundary < boundary))) {
    best = distance;
    boundary = cell.boundary;
  }
  const double delta = point[axis] - cell.center[axis];
  if (delta < 0.0) {
    search(point, first, split, 1 - axis, best, boundary);
    if (delta * delta <= best) {
      search(point, split + 1, end, 1 - axis, best, boundary);
    }
  } else {
    search(point, split + 1, end, 1 - axis, best, boundary);
    if (delta * delta <= best) {
      search(point, first, split, 1 - axis, best, boundary);
    }
  }
}

MapPoint StaticMap::inspect(const Eigen::Vector2d & point, double radius) const noexcept
{
  const Eigen::Vector2d local = grid_from_map_ * (point - grid_.origin);
  const Eigen::Vector2d index = (local / grid_.resolution).array().floor();
  if (!index.allFinite() || index.minCoeff() < 0.0 ||
    index.x() >= grid_.width || index.y() >= grid_.height ||
    grid_.cells[static_cast<std::size_t>(index.y()) * grid_.width +
      static_cast<std::size_t>(index.x())] == -1)
  {
    return {};
  }
  std::uint32_t boundary = 0;
  double best = radius * radius;
  search(local, 0, occupied_.size(), 0, best, boundary);
  return {true, boundary, boundary == 0 ? std::numeric_limits<double>::infinity() :
    std::sqrt(best)};
}

bool valid_parameters(const BackgroundParameters & p) noexcept
{
  return std::isfinite(p.base_distance) && p.base_distance > 0.0 &&
         std::isfinite(p.localization_bound) && p.localization_bound >= 0.0 &&
         std::isfinite(p.extrinsic_bound) && p.extrinsic_bound >= 0.0 &&
         std::isfinite(p.range_sigma) && p.range_sigma > 0.0 &&
         std::isfinite(p.ambiguity_margin) && p.ambiguity_margin >= 0.0;
}

Classification classify_background(const StaticMap & map, const Cluster & group,
  const std::vector<ProjectedBeam> & beams, const BackgroundParameters & p)
{
  const double grid_radius = map.resolution() / std::sqrt(2.0);
  const double band = grid_radius + std::hypot(
    p.base_distance, std::hypot(p.localization_bound, std::hypot(p.extrinsic_bound, p.range_sigma)));
  const double search_radius = band + p.ambiguity_margin;
  std::unordered_map<std::uint32_t, std::size_t> support;
  std::size_t same_boundary = 0;
  bool near_boundary = false;
  for (std::size_t i = 0; i < group.size; ++i) {
    const auto cell = map.inspect(beams[group.index(i, beams.size())].map, search_radius);
    if (!cell.known) {
      return Classification::unknown;
    }
    near_boundary |= cell.boundary != 0;
    if (cell.boundary != 0 && cell.distance <= band) {
      same_boundary = std::max(same_boundary, ++support[cell.boundary]);
    }
  }
  if (10 * same_boundary >= 9 * group.size && (group.flags & possible_merge) == 0) {
    return Classification::static_supported;
  }
  return near_boundary ? Classification::unknown : Classification::potential_dynamic;
}

}  // namespace cmr::tracking
