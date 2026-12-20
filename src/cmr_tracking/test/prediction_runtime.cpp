#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <vector>

#include "cmr_tracking/prediction.hpp"

int main()
{
  using namespace cmr::tracking;
  constexpr int warmup = 1'000;
  constexpr int samples = 10'000;
  bool passed = true;
  for (int count : {1, 3, 6, 10}) {
    Track target;
    target.id = 1;
    target.lifecycle = Lifecycle::confirmed;
    target.filter.covariance = Eigen::Matrix4d::Identity();
    target.filter.x << 0.0, 0.5, 0.3, -0.2;
    std::vector<Track> tracks(count, target);
    for (int repeat = 1; repeat <= 3; ++repeat) {
      std::vector<double> times;
      times.reserve(samples);
      double summary = 0;
      for (int frame = -warmup; frame < samples; ++frame) {
        const auto start = std::chrono::steady_clock::now();
        for (auto & track : tracks) {
          track.filter.x[0] += .001;
          const auto prediction = predict_track(track, 0.5);
          if (!prediction) {
            return 1;
          }
          summary += prediction->points.back().position.x();
        }
        const auto end = std::chrono::steady_clock::now();
        if (frame >= 0) {
          times.push_back(std::chrono::duration<double, std::milli>(end - start).count());
        }
      }
      std::sort(times.begin(), times.end());
      const auto percentile = [&](double q) {return times[std::ceil(q * samples) - 1];};
      passed &= count != 10 || percentile(.99) <= 2.0;
      std::cout << "{\"targets\":" << count << ",\"run\":" << repeat <<
        ",\"frames\":" << samples << ",\"p50_ms\":" << percentile(.50) <<
        ",\"p95_ms\":" << percentile(.95) << ",\"p99_ms\":" << percentile(.99) <<
        ",\"max_ms\":" << times.back() << ",\"checksum\":" << summary << "}\n";
    }
  }
  return passed ? 0 : 1;
}
