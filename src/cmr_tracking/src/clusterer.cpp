#include "cmr_tracking/clusterer.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace cmr::tracking {
namespace {

constexpr std::uint32_t minimum_points = 3;

bool valid(const ProjectedBeam & beam)
{
  return beam.sample.validity == RangeStatus::valid;
}

}  // namespace

bool valid_parameters(const ClusterParameters & p) noexcept
{
  return std::isfinite(p.base_gap) && p.base_gap > 0.0 &&
         std::isfinite(p.angular_gain) && p.angular_gain >= 0.0 &&
         p.max_object_points >= minimum_points && p.max_object_points <= max_scan_beams;
}

std::size_t Cluster::index(std::size_t offset, std::size_t scan_size) const noexcept
{
  const std::size_t position = beams.first + offset;
  return position < scan_size ? position : position - scan_size;
}

Clusterer::Clusterer(ClusterParameters p) : parameters_(p)
{
  if (!valid_parameters(p)) {
    throw std::invalid_argument("invalid clustering parameters");
  }
}

double Clusterer::jump_threshold(double first, double second, double angle_gap) const noexcept
{
  const double chord = 2.0 * std::min(first, second) * std::sin(std::abs(angle_gap) * 0.5);
  return parameters_.base_gap + parameters_.angular_gain * chord;
}

ClusterResult Clusterer::cluster(
  const std::vector<ProjectedBeam> & beams, double angle_increment, double seam_angle) const
{
  ClusterResult out;
  if (beams.size() > max_scan_beams) {
    out.over_capacity = true;
    return out;
  }
  const auto distance = [&](std::size_t i, std::size_t j) {
    return (beams[i].odom - beams[j].odom).norm();
  };
  const double chord_factor = parameters_.angular_gain * 2.0 *
    std::sin(std::abs(angle_increment) * 0.5);
  const auto threshold = [&](std::size_t i, std::size_t j) {
    return parameters_.base_gap + chord_factor *
           std::min(beams[i].sample.range, beams[j].sample.range);
  };

  std::vector<Cluster> segments;
  for (std::uint32_t i = 0; i < beams.size(); ++i) {
    if (!valid(beams[i])) {
      out.nonfinite_ranges += beams[i].sample.validity == RangeStatus::nonfinite;
      out.outside_limits += beams[i].sample.validity == RangeStatus::outside_limits;
      continue;
    }
    if (i != 0 && valid(beams[i - 1]) && distance(i - 1, i) <= threshold(i - 1, i)) {
      segments.back().beams.last = i;
      ++segments.back().size;
    } else {
      segments.push_back({{i, i}, 1});
    }
  }

  if (seam_angle >= 0.0 && segments.size() > 1 && valid(beams.front()) && valid(beams.back())) {
    const std::size_t last = beams.size() - 1;
    if (distance(last, 0) <= jump_threshold(
        beams[last].sample.range, beams[0].sample.range, seam_angle))
    {
      segments.front().beams.first = segments.back().beams.first;
      segments.front().size += segments.back().size;
      segments.pop_back();
    }
  }

  const auto inspect_break = [&](Cluster & left, Cluster & right, std::size_t gap) {
    const auto i = left.beams.last;
    const auto j = right.beams.first;
    const double range_difference = beams[i].sample.range - beams[j].sample.range;
    const double limit = threshold(i, j);
    if (gap <= 3 && distance(i, j) <= 1.75 * limit) {
      left.flags |= possible_split;
      right.flags |= possible_split;
    }
    if (std::abs(range_difference) > std::max(0.15, 1.5 * limit)) {
      (range_difference > 0.0 ? left : right).flags |= partial_visibility;
    }
  };

  for (std::size_t i = 1; i < segments.size(); ++i) {
    auto & left = segments[i - 1];
    auto & right = segments[i];
    inspect_break(left, right, right.beams.first - left.beams.last);
  }
  if (segments.size() > 1 && seam_angle >= 0.0) {
    auto & left = segments.back();
    auto & right = segments.front();
    inspect_break(left, right, (beams.size() + right.beams.first - left.beams.last) % beams.size());
  } else if (!segments.empty() && seam_angle < 0.0) {
    if (segments.front().beams.first == 0) {
      segments.front().flags |= partial_visibility;
    }
    if (segments.back().beams.last + 1 == beams.size()) {
      segments.back().flags |= partial_visibility;
    }
  }

  for (auto & segment : segments) {
    if (segment.size < minimum_points) {
      out.below_minimum.push_back(segment.beams);
      continue;
    }
    ++out.candidate_count;
    out.large_clusters += segment.size > parameters_.max_object_points;
    // A range discontinuity inside an otherwise connected cluster is a
    // possible occlusion boundary. Support on both sides avoids single-beam noise.
    for (std::size_t offset = minimum_points; offset + minimum_points <= segment.size; ++offset) {
      const auto i = segment.index(offset - 1, beams.size());
      const auto j = segment.index(offset, beams.size());
      const double limit = i + 1 == j ? threshold(i, j) :
        jump_threshold(beams[i].sample.range, beams[j].sample.range, seam_angle);
      if (std::abs(beams[i].sample.range - beams[j].sample.range) >= 0.8 * limit) {
        segment.flags |= possible_merge;
        break;
      }
    }
    if (out.groups.size() < max_detections) {
      out.groups.push_back(segment);
    }
  }
  out.over_capacity = out.candidate_count > max_detections;
  if (out.over_capacity) {
    out.groups.clear();
  }
  return out;
}

}  // namespace cmr::tracking
