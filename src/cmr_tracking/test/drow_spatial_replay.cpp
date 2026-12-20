// DROW v2 spatial replay with the production scan projection and clusterer.
#include "cmr_tracking/detection.hpp"

#include <iomanip>
#include <iostream>
#include <vector>

int main()
{
  using namespace cmr::tracking;
  constexpr std::size_t size = 450;
  constexpr double span = full_turn * 225.0 / 360.0;
  std::vector<float> ranges(size);
  const Clusterer clusterer({});
  std::vector<ProjectedBeam> projected;
  projected.reserve(size);
  std::cout << "sequence,recorded_time_s,finite_in_range,invalid,clusters,large,over_capacity\n";
  std::cout << std::setprecision(17);
  std::uint64_t sequence = 0;
  double recorded_time = 0.0;
  while (std::cin >> sequence >> recorded_time) {
    for (auto & range : ranges) {
      if (!(std::cin >> range)) {
        return 2;
      }
    }
    const ScanView view{0, -span / 2.0, span / 2.0, span / (size - 1),
      0.01, 29.95, 0.0, 0.0, ranges};
    // The parameter enables polar projection only in this offline tool.
    // DROW gives no per-beam acquisition time to the production ROS detector.
    const auto layout = validate_scan(view, true);
    if (layout.status != ScanStatus::valid) {
      return 3;
    }
    projected.clear();
    std::size_t valid = 0;
    for (const auto & beam : project_scan(view, layout)) {
      projected.push_back(transform_beam(beam, {}));
      valid += beam.validity == RangeStatus::valid;
    }
    const auto result = clusterer.cluster(projected, view.angle_increment, layout.seam_angle);
    std::cout << sequence << ',' << recorded_time << ',' << valid << ',' << size - valid << ',' <<
      result.groups.size() << ',' << result.large_clusters << ',' << result.over_capacity << '\n';
  }
  return std::cin.eof() && std::cout ? 0 : 4;
}
