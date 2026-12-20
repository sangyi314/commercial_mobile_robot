#include <cmr_interfaces/msg/detection_array.hpp>
#include <cmr_interfaces/msg/prediction_array.hpp>
#include <cmr_interfaces/msg/track_array.hpp>
#include <cmr_tracking/prediction.hpp>
#include <cmr_tracking/track_manager.hpp>
#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <memory>

namespace cmr::tracking_ros {
namespace {

using namespace std::chrono_literals;
using tracking::Nanoseconds;
using SteadyClock = std::chrono::steady_clock;
using Detections = cmr_interfaces::msg::DetectionArray;
using Tracks = cmr_interfaces::msg::TrackArray;
using Predictions = cmr_interfaces::msg::PredictionArray;

class TrackingNode final : public rclcpp::Node
{
public:
  TrackingNode() : Node("tracking")
  {
    output_ = create_publisher<Tracks>("tracks", 5);
    predictions_ = create_publisher<Predictions>("predictions", 5);
    input_ = create_subscription<Detections>("detections", 5,
      [this](const Detections & msg) {receive_detections(msg);});
    // A committed detection can precede its clock tick on the other DDS topic.
    // Retry that hand-off promptly, and keep periodic coasting at 20 Hz.
    timer_ = create_wall_timer(5ms, [this] {publish_tracks();});
  }

private:
  void receive_detections(const Detections & msg)
  {
    const auto & time = msg.header.stamp;
    if (time.sec < 0 || time.nanosec >= 1'000'000'000U || msg.header.frame_id != "odom") {
      return;
    }
    const Nanoseconds stamp = static_cast<Nanoseconds>(time.sec) * 1'000'000'000 + time.nanosec;
    const auto clock = now().nanoseconds();
    // The producer has already observed the shared clock. DDS can deliver it
    // slightly later to this node than the batch.
    if (clock <= 0 || stamp <= 0 || stamp - clock > tracking::future_tolerance_ns ||
      clock - stamp > tracking::scan_max_age_ns)
    {
      return;
    }
    tracking::DetectionFrame frame{stamp, {}, msg.complete};
    frame.detections.reserve(msg.detections.size());
    for (const auto & detection : msg.detections) {
      Eigen::Matrix2d covariance;
      covariance << detection.covariance[0], detection.covariance[1],
        detection.covariance[2], detection.covariance[3];
      frame.detections.push_back({static_cast<std::uint32_t>(frame.detections.size() + 1),
        {detection.position[0], detection.position[1]},
        {detection.extent_xyxy[0], detection.extent_xyxy[1]},
        {detection.extent_xyxy[2], detection.extent_xyxy[3]},
        covariance, 0, {}, static_cast<tracking::Classification>(detection.classification), 0});
    }
    const auto update = manager_.step(frame);
    if (!update.committed()) {
      RCLCPP_DEBUG(get_logger(), "Rejected detection frame: %d", static_cast<int>(update.status));
      return;
    }
    publish_tracks();
  }

  void publish_tracks()
  {
    const auto stamp = now().nanoseconds();
    const auto last_input = manager_.reference_time();
    if (stamp <= last_output_ || !last_input || stamp < *last_input) {
      return;
    }
    const auto steady = SteadyClock::now();
    if (*last_input == last_published_input_ && steady < next_coast_) {
      return;
    }
    const auto snapshot = manager_.snapshot(stamp);
    if (!snapshot) {
      return;
    }
    Tracks output;
    output.header.stamp = rclcpp::Time(stamp, RCL_ROS_TIME);
    output.header.frame_id = "odom";
    Predictions predictions;
    predictions.header = output.header;
    for (const auto & track : snapshot->tracks) {
      auto & msg = output.tracks.emplace_back();
      msg.track_id = track.id;
      for (int row = 0; row < 4; ++row) {
        msg.state[row] = track.filter.x[row];
        for (int column = 0; column < 4; ++column) {
          msg.covariance[4 * row + column] = track.filter.covariance(row, column);
        }
      }
      msg.observation_age_s = track.observation_age() * 1e-9;
      const bool no_recent_scan = stamp - *last_input > tracking::scan_max_age_ns;
      const auto lifecycle = track.lifecycle == tracking::Lifecycle::confirmed && no_recent_scan ?
        tracking::Lifecycle::coasting : track.lifecycle;
      msg.lifecycle = static_cast<std::uint8_t>(lifecycle);
      const auto forecast = tracking::predict_track(track, manager_.acceleration_density());
      if (forecast) {
        auto & prediction = predictions.predictions.emplace_back();
        prediction.track_id = track.id;
        prediction.observation_age_s = msg.observation_age_s;
        prediction.valid_until = rclcpp::Time(forecast->valid_until, RCL_ROS_TIME);
        for (const auto & point : forecast->points) {
          auto & sample = prediction.points.emplace_back();
          sample.offset = rclcpp::Duration::from_nanoseconds(point.offset);
          sample.position = {point.position.x(), point.position.y()};
          sample.covariance = {point.covariance(0, 0), point.covariance(0, 1),
            point.covariance(1, 0), point.covariance(1, 1)};
        }
      }
    }
    last_output_ = stamp;
    last_published_input_ = *last_input;
    next_coast_ = steady + 50ms;
    output_->publish(output);
    predictions_->publish(predictions);
    manager_.expire_tracks(stamp);
  }

  tracking::TrackManager manager_;
  Nanoseconds last_output_{0};
  Nanoseconds last_published_input_{0};
  SteadyClock::time_point next_coast_;
  rclcpp::Publisher<Tracks>::SharedPtr output_;
  rclcpp::Publisher<Predictions>::SharedPtr predictions_;
  rclcpp::Subscription<Detections>::SharedPtr input_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace
}  // namespace cmr::tracking_ros

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cmr::tracking_ros::TrackingNode>());
  rclcpp::shutdown();
  return 0;
}
