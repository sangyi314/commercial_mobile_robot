// Offline Release workload for the same pure detector target used by the ROS node.
#include "cmr_tracking/detection.hpp"

#include <sys/resource.h>

#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using namespace cmr::tracking;

constexpr int width = 384;
constexpr double spacing = 0.05;
constexpr double resolution = full_turn / (max_scan_beams - 1);
constexpr double angle_min = -full_turn / 2.0;

StaticMap make_map()
{
  std::vector<std::int8_t> cells(width * width, 0);
  for (int y = 0; y < width; ++y) {
    for (int x = 0; x < width; ++x) {
      const double u = std::abs(-9.6 + (x + 0.5) * spacing);
      const double v = std::abs(-9.6 + (y + 0.5) * spacing);
      if (std::max(u, v) > 5.97 && std::max(u, v) < 6.05) {
        cells[y * width + x] = 100;
      }
    }
  }
  return StaticMap({width, width, spacing, {-9.6, -9.6}, 0, std::move(cells)});
}

double cpu_seconds(const rusage & sample)
{
  return static_cast<double>(sample.ru_utime.tv_sec + sample.ru_stime.tv_sec) +
    static_cast<double>(sample.ru_utime.tv_usec + sample.ru_stime.tv_usec) / 1e6;
}

}  // namespace

int main(int argc, char ** argv)
try {
  if (argc != 3) {
    std::cerr << "usage: detection_runtime recorded-4096-float32.bin metrics.csv\n";
    return 2;
  }
  std::ifstream input(argv[1], std::ios::binary);
  std::vector<float> ranges(max_scan_beams);
  if (!input.read(reinterpret_cast<char *>(ranges.data()), ranges.size() * sizeof(float)) ||
    input.peek() != EOF)
  {
    throw std::runtime_error("expected one frozen frame of 4096 little-endian float32 ranges");
  }
  std::ofstream csv(argv[2]);
  csv.exceptions(std::ios::badbit | std::ios::failbit);
  csv << "run,frame,time_ns,detections,potential_dynamic\n";
  const ScanView scan{100'000'000, angle_min, -angle_min, resolution,
    0.05, 20.0, 0.0, 0.0, ranges};
  const auto map = make_map();
  const Detector detector({}, {}, {});
  const EgoCovariance ego{{0.0, 0.0}, 0.001 * Eigen::Matrix3d::Identity(), false};
  std::vector<ProjectedBeam> points;
  points.reserve(max_scan_beams);
  for (int run = 1; run <= 3; ++run) {
    constexpr int warmup = 1000;
    constexpr int sample_count = 10000;
    std::array<long long, sample_count> durations{};
    std::array<unsigned, sample_count> totals{}, potentials{};
    rusage before{}, after{};
    if (getrusage(RUSAGE_SELF, &before) != 0) {
      throw std::runtime_error("cannot read detector resource accounting");
    }
    const auto wall_start = std::chrono::steady_clock::now();
    for (int i = -warmup; i < sample_count; ++i) {
      const auto start = std::chrono::steady_clock::now();
      const auto layout = validate_scan(scan, true);
      const auto beams = project_scan(scan, layout);
      points.clear();
      for (const auto & beam : beams) {
        points.push_back(transform_beam(beam, {}));
      }
      const auto output = detector.detect(points, scan.angle_increment, layout.seam_angle, &map, ego);
      const auto stop = std::chrono::steady_clock::now();
      unsigned targets = 0;
      for (const auto & d : output.detections) {
        targets += d.classification == Classification::potential_dynamic;
      }
      if (layout.status != ScanStatus::valid || beams.size() != max_scan_beams ||
        output.status != DetectionStatus::valid || targets != 10)
      {
        throw std::runtime_error("frozen workload did not yield ten distinct nonstatic targets");
      }
      if (i >= 0) {
        durations[i] = std::chrono::duration_cast<std::chrono::nanoseconds>(stop - start).count();
        totals[i] = output.detections.size();
        potentials[i] = targets;
      }
    }
    const auto wall_end = std::chrono::steady_clock::now();
    if (getrusage(RUSAGE_SELF, &after) != 0) {
      throw std::runtime_error("cannot read detector resource accounting");
    }
    const double elapsed = std::chrono::duration<double>(wall_end - wall_start).count();
    std::cout << std::setprecision(10) << run << ',' << cpu_seconds(after) - cpu_seconds(before)
              << ',' << elapsed << ',' << after.ru_maxrss << '\n';
    for (int i = 0; i < sample_count; ++i) {
      csv << run << ',' << i << ',' << durations[i] << ',' << totals[i] << ',' << potentials[i] << '\n';
    }
  }
  return 0;
} catch (const std::exception & error) {
  std::cerr << error.what() << '\n';
  return 1;
}
