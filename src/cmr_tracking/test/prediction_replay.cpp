// Deterministic replay of detector results. The stream contains no ground truth.
#include "cmr_tracking/prediction.hpp"
#include "cmr_tracking/track_manager.hpp"

#include <iomanip>
#include <iostream>
#include <limits>

namespace {

using namespace cmr::tracking;

template<typename Derived>
void array(const Eigen::MatrixBase<Derived> & values)
{
  std::cout << '[';
  for (Eigen::Index row = 0; row < values.rows(); ++row) {
    for (Eigen::Index column = 0; column < values.cols(); ++column) {
      if (row != 0 || column != 0) {
        std::cout << ',';
      }
      std::cout << values(row, column);
    }
  }
  std::cout << ']';
}

void write_track(const Track & track, double density)
{
  std::cout << "{\"id\":" << track.id << ",\"lifecycle\":" << static_cast<int>(track.lifecycle) <<
    ",\"last_observed_ns\":" << track.last_observed << ",\"state\":";
  array(track.filter.x);
  std::cout << ",\"P\":";
  array(track.filter.covariance);
  const auto prediction = predict_track(track, density);
  if (prediction) {
    std::cout << ",\"expiry_ns\":" << prediction->valid_until << ",\"points\":[";
    const char * separator = "";
    for (const auto & point : prediction->points) {
      std::cout << separator << "{\"offset_ns\":" << point.offset << ",\"xy\":";
      array(point.position);
      std::cout << ",\"cov\":";
      array(point.covariance);
      std::cout << '}';
      separator = ",";
    }
    std::cout << ']';
  }
  std::cout << '}';
}

}  // namespace

int main()
{
  TrackManager manager;
  std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
  std::cin >> std::ws;
  while (std::cin.peek() != EOF) {
    DetectionFrame frame{};
    unsigned complete = 0;
    std::size_t size = 0;
    if (!(std::cin >> frame.reference_time >> complete >> size) || complete > 1 ||
      size > max_detections)
    {
      return 2;
    }
    frame.complete = complete != 0;
    for (std::size_t i = 0; i < size; ++i) {
      Detection d{};
      unsigned classification = 0;
      if (!(std::cin >> d.centroid.x() >> d.centroid.y() >>
        d.covariance(0, 0) >> d.covariance(0, 1) >> d.covariance(1, 0) >> d.covariance(1, 1) >>
        d.extent_min.x() >> d.extent_min.y() >> d.extent_max.x() >> d.extent_max.y() >>
        classification) || classification > static_cast<unsigned>(Classification::unknown))
      {
        return 3;
      }
      d.id = static_cast<std::uint32_t>(i + 1);
      d.classification = static_cast<Classification>(classification);
      frame.detections.push_back(d);
    }
    const auto result = manager.step(frame);
    const auto snapshot = result.committed() ? manager.snapshot(frame.reference_time) : std::nullopt;
    std::cout << "{\"stamp_ns\":" << frame.reference_time <<
      ",\"status\":" << static_cast<int>(result.status) << ",\"tracks\":[";
    if (snapshot) {
      const char * separator = "";
      for (const auto & track : snapshot->tracks) {
        std::cout << separator;
        write_track(track, manager.acceleration_density());
        separator = ",";
      }
      manager.expire_tracks(frame.reference_time);
    }
    std::cout << "],\"constraints\":[";
    const char * separator = "";
    for (const auto & edge : result.candidates) {
      std::cout << separator << '[' << edge.track_id << ',' << edge.detection_id << ',' <<
        edge.nis << ',' << edge.statistical_gate << ',' << edge.physical_gate << ',' <<
        edge.ambiguous << ',' << edge.matched << ']';
      separator = ",";
    }
    std::cout << "]}\n";
    std::cin >> std::ws;
  }
  return std::cout.good() ? 0 : 4;
}
