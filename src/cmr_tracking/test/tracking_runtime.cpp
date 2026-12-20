#include "cmr_tracking/track_manager.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <vector>

namespace {
using namespace cmr::tracking;

constexpr unsigned warmup_frames = 1000;
constexpr unsigned measured_frames = 10'000;

DetectionFrame initial_frame(std::size_t count)
{
  DetectionFrame frame{0, {}};
  for (std::size_t i = 0; i < count; ++i) {
    const Eigen::Vector2d position(1.1 * (i % 8), 1.1 * (i / 8));
    const Eigen::Vector2d half_extent(0.08, 0.08);
    frame.detections.push_back({static_cast<std::uint32_t>(i + 1),
      position, position - half_extent, position + half_extent,
      0.0064 * Eigen::Matrix2d::Identity(), 6, {0, 5}, Classification::potential_dynamic, 0});
  }
  return frame;
}

double percentile(const std::vector<double> & sorted, double fraction)
{
  return sorted[static_cast<std::size_t>(std::ceil(fraction * sorted.size())) - 1];
}

bool run(unsigned count, unsigned repetition)
{
  auto frame = initial_frame(count);
  TrackManager manager;

  std::vector<double> samples;
  samples.reserve(measured_frames);
  std::uint64_t candidate_count = 0;
  for (unsigned i = 0; i < warmup_frames + measured_frames; ++i) {
    frame.reference_time = 200'000'000LL * (i + 1);
    const Eigen::Vector2d offset(0.06 * std::sin(i * 0.03), 0.04 * std::cos(i * 0.027));
    for (std::size_t j = 0; j < count; ++j) {
      auto & detection = frame.detections[j];
      detection.centroid = Eigen::Vector2d(1.1 * (j % 8), 1.1 * (j / 8)) + offset;
      detection.extent_min = detection.centroid.array() - 0.08;
      detection.extent_max = detection.centroid.array() + 0.08;
    }
    const auto begin = std::chrono::steady_clock::now();
    const auto update = manager.step(frame);
    const auto view = manager.snapshot(frame.reference_time);
    const auto elapsed = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - begin).count();
    if (!update.committed() || !view || view->tracks.size() != count) {
      return false;
    }
    if (i >= warmup_frames) {
      candidate_count += update.candidates.size();
      samples.push_back(elapsed);
    }
  }
  const auto snapshot = manager.snapshot(frame.reference_time);
  auto overflow = initial_frame(max_tracks + 1);
  overflow.reference_time = frame.reference_time + 200'000'000;
  const bool rejected = manager.step(overflow).status == TrackStatus::capacity &&
    manager.reference_time() == snapshot->reference_time;
  std::sort(samples.begin(), samples.end());
  const double p99 = percentile(samples, 0.99);
  std::cout << std::setprecision(10)
            << "{\"targets\":" << count << ",\"run\":" << repetition
            << ",\"warmup\":" << warmup_frames << ",\"samples\":" << samples.size()
            << ",\"candidates\":" << candidate_count
            << ",\"mean_ms\":"
            << std::accumulate(samples.begin(), samples.end(), 0.0) / samples.size()
            << ",\"p50_ms\":" << percentile(samples, 0.50)
            << ",\"p95_ms\":" << percentile(samples, 0.95)
            << ",\"p99_ms\":" << p99 << ",\"p999_ms\":" << percentile(samples, 0.999)
            << ",\"max_ms\":" << samples.back()
            << ",\"overflow_rejected\":" << (rejected ? "true" : "false") << "}" << std::endl;
  return rejected && (count != 10 || p99 <= 5.0);
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc > 2) {
    return EXIT_FAILURE;
  }
  const unsigned only = argc == 2 ? std::strtoul(argv[1], nullptr, 10) : 0;
  bool ok = true;
  for (unsigned targets : {1U, 3U, 6U, 10U, 64U}) {
    if (only != 0 && targets != only) {
      continue;
    }
    for (unsigned repetition = 1; repetition <= 3; ++repetition) {
      ok = run(targets, repetition) && ok;
    }
  }
  return ok ? EXIT_SUCCESS : EXIT_FAILURE;
}
