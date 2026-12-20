#include <cmr_interfaces/msg/detection_array.hpp>
#include <cmr_tracking/covariance.hpp>
#include <cmr_tracking/detection.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2_ros/buffer.hpp>

#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <iterator>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>

namespace cmr::tracking_ros {
namespace {

using namespace std::chrono_literals;
using tracking::Nanoseconds;
using Scan = sensor_msgs::msg::LaserScan;
using Odom = nav_msgs::msg::Odometry;
using Grid = nav_msgs::msg::OccupancyGrid;
using Detections = cmr_interfaces::msg::DetectionArray;
using Transform = geometry_msgs::msg::TransformStamped;
using Steady = std::chrono::steady_clock;

// A scan may arrive before the next 30 Hz odometry sample that brackets it.
constexpr auto pose_wait = 75ms;
constexpr std::size_t pose_history = 64;

Nanoseconds stamp_ns(const builtin_interfaces::msg::Time & stamp)
{
  if (stamp.sec < 0 || stamp.nanosec >= 1'000'000'000U) {
    return -1;
  }
  return static_cast<Nanoseconds>(stamp.sec) * 1'000'000'000 + stamp.nanosec;
}

tf2::Quaternion quaternion(const geometry_msgs::msg::Quaternion & q)
{
  return {q.x, q.y, q.z, q.w};
}

tracking::ScanView scan_view(const Scan & scan)
{
  return {stamp_ns(scan.header.stamp), scan.angle_min, scan.angle_max, scan.angle_increment,
    scan.range_min, scan.range_max, scan.scan_time, scan.time_increment, scan.ranges};
}

class DetectionNode final : public rclcpp::Node
{
public:
  DetectionNode()
  : Node("detection"), transforms_(get_clock(), tf2::durationFromSec(1.0)),
    instantaneous_(declare_parameter("instantaneous_scan", false)),
    detector_{{}, {}, {declare_parameter("range_sigma", .010),
      declare_parameter("angle_sigma", .00505), declare_parameter("occlusion_sigma", .080),
      declare_parameter("floor_sigma", .030)}}
  {
    const auto mount = declare_parameter("scan_mount", std::vector<double>{});
    if (mount.size() != 12 || !std::all_of(mount.begin(), mount.end(), finite)) {
      throw std::invalid_argument("scan_mount requires two fixed URDF xyz/rpy pairs");
    }
    Transform extrinsic;
    extrinsic.header.frame_id = "base_footprint";
    extrinsic.child_frame_id = "base_scan";
    const auto fixed_transform = [&mount](std::size_t offset) {
        tf2::Quaternion rotation;
        rotation.setRPY(mount[offset + 3], mount[offset + 4], mount[offset + 5]);
        return tf2::Transform(rotation, tf2::Vector3(mount[offset], mount[offset + 1], mount[offset + 2]));
      };
    const auto lidar = fixed_transform(0) * fixed_transform(6);
    extrinsic.transform.translation.x = lidar.getOrigin().x();
    extrinsic.transform.translation.y = lidar.getOrigin().y();
    extrinsic.transform.translation.z = lidar.getOrigin().z();
    const auto rotation = lidar.getRotation();
    extrinsic.transform.rotation.x = rotation.x();
    extrinsic.transform.rotation.y = rotation.y();
    extrinsic.transform.rotation.z = rotation.z();
    extrinsic.transform.rotation.w = rotation.w();
    if (!transforms_.setTransform(extrinsic, "fixed URDF", true)) {
      throw std::invalid_argument("invalid lidar extrinsic");
    }

    const auto alignment = declare_parameter("map_from_odom", std::vector<double>{});
    if (!alignment.empty()) {
      if (alignment.size() != 3 || !std::all_of(alignment.begin(), alignment.end(), finite)) {
        throw std::invalid_argument("map_from_odom requires qualified x, y and yaw");
      }
      map_rotation_ = Eigen::Rotation2Dd(alignment[2]).toRotationMatrix();
      map_offset_ = Eigen::Vector2d(alignment[0], alignment[1]);
      map_sub_ = create_subscription<Grid>("map", rclcpp::QoS(1).transient_local(),
        [this](const Grid & msg) {set_map(msg);});
    }
    output_ = create_publisher<Detections>("detections", 5);
    pose_sub_ = create_subscription<Odom>("odometry/filtered", 10,
      [this](const Odom & msg) {receive_pose(msg);});
    scan_sub_ = create_subscription<Scan>("scan", rclcpp::SensorDataQoS(),
      [this](Scan::ConstSharedPtr msg) {receive_scan(std::move(msg));});
    retry_ = create_wall_timer(2ms, [this] {process_scan();});
  }

private:
  struct PoseCovariance
  {
    Nanoseconds stamp;
    Eigen::Matrix3d covariance;
  };

  struct WaitingScan
  {
    Scan::ConstSharedPtr scan;
    tracking::ScanLayout layout;
    Steady::time_point deadline;
  };

  static bool finite(double value) {return std::isfinite(value);}

  void set_map(const Grid & msg)
  {
    if (map_ || msg.header.frame_id != "map") {
      return;
    }
    const auto & pose = msg.info.origin;
    const auto q = quaternion(pose.orientation);
    if (!finite(q.length2()) || std::abs(q.length2() - 1.0) > 1e-3) {
      return;
    }
    double roll, pitch, yaw;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    if (std::abs(roll) > 1e-6 || std::abs(pitch) > 1e-6) {
      return;
    }
    try {
      map_.emplace(tracking::Grid{msg.info.width, msg.info.height, msg.info.resolution,
        {pose.position.x, pose.position.y}, yaw, msg.data});
    } catch (const std::invalid_argument & error) {
      RCLCPP_WARN(get_logger(), "Static map rejected: %s", error.what());
    }
  }

  void receive_pose(const Odom & msg)
  {
    const auto stamp = stamp_ns(msg.header.stamp);
    if (stamp <= 0 || msg.header.frame_id != "odom" || msg.child_frame_id != "base_footprint" ||
      (!poses_.empty() && stamp <= poses_.back().stamp))
    {
      return;
    }

    const auto & position = msg.pose.pose.position;
    const auto & orientation = msg.pose.pose.orientation;
    const double norm = quaternion(orientation).length2();
    Eigen::Matrix3d covariance;
    constexpr std::array<int, 3> axes{0, 1, 5};
    for (int row = 0; row < 3; ++row) {
      for (int column = 0; column < 3; ++column) {
        covariance(row, column) = msg.pose.covariance[axes[row] * 6 + axes[column]];
      }
    }
    if (!finite(position.x) || !finite(position.y) || !finite(position.z) ||
      !finite(norm) || std::abs(norm - 1.0) > 1e-3 ||
      tracking::covariance_status(covariance) != tracking::CovarianceStatus::available)
    {
      return;
    }

    Transform pose;
    pose.header = msg.header;
    pose.child_frame_id = msg.child_frame_id;
    pose.transform.translation.x = position.x;
    pose.transform.translation.y = position.y;
    pose.transform.translation.z = position.z;
    pose.transform.rotation = orientation;
    if (!transforms_.setTransform(pose, "validated EKF", false)) {
      return;
    }
    if (!poses_.empty() && stamp - poses_.back().stamp > tracking::odom_max_age_ns) {
      poses_.clear();  // do not interpolate across a break in estimation
    }
    poses_.push_back({stamp, covariance});
    if (poses_.size() > pose_history) {
      poses_.pop_front();
    }
    process_scan();
  }

  void receive_scan(Scan::ConstSharedPtr msg)
  {
    const auto view = scan_view(*msg);
    const auto layout = tracking::validate_scan(view, instantaneous_);
    const auto now_ns = now().nanoseconds();
    if (msg->header.frame_id != "base_scan" || view.stamp <= 0 ||
      layout.status != tracking::ScanStatus::valid || view.stamp <= last_scan_ ||
      layout.end <= last_detection_ ||
      (now_ns > 0 && (now_ns - view.stamp > tracking::scan_max_age_ns ||
      layout.end - now_ns > tracking::future_tolerance_ns)))
    {
      return;
    }
    last_scan_ = view.stamp;
    pending_ = WaitingScan{std::move(msg), layout, Steady::now() + pose_wait};
    process_scan();
  }

  Transform lookup(const std::string & child, Nanoseconds ns) const
  {
    return transforms_.lookupTransform("odom", child, tf2::TimePoint(std::chrono::nanoseconds(ns)));
  }

  tracking::BeamTransform beam_transform(const Transform & msg) const
  {
    const tf2::Matrix3x3 rotation(quaternion(msg.transform.rotation));
    Eigen::Matrix2d rotation_xy;
    rotation_xy << rotation[0][0], rotation[0][1], rotation[1][0], rotation[1][1];
    return {rotation_xy, {msg.transform.translation.x, msg.transform.translation.y},
      map_rotation_, map_offset_};
  }

  void process_scan()
  {
    if (!pending_) {
      return;
    }
    const auto view = scan_view(*pending_->scan);
    const auto stamp = pending_->layout.end;
    const auto now_ns = now().nanoseconds();
    if (Steady::now() >= pending_->deadline || now_ns - view.stamp > tracking::scan_max_age_ns) {
      pending_.reset();
      return;
    }
    if (poses_.empty() || stamp > now_ns || stamp > poses_.back().stamp) {
      return;
    }
    if (view.stamp < poses_.front().stamp) {
      pending_.reset();
      return;
    }

    auto scan = std::move(*pending_);
    pending_.reset();
    try {
      publish_scan(scan, view, stamp);
    } catch (const tf2::TransformException & error) {
      RCLCPP_DEBUG(get_logger(), "Scan transform unavailable: %s", error.what());
    }
  }

  void publish_scan(const WaitingScan & scan, const tracking::ScanView & view, Nanoseconds stamp)
  {
    auto upper = std::lower_bound(poses_.begin(), poses_.end(), stamp,
      [](const PoseCovariance & pose, Nanoseconds time) {return pose.stamp < time;});
    Eigen::Matrix3d covariance = upper->covariance;
    if (upper->stamp != stamp) {
      const auto lower = std::prev(upper);
      const double weight = static_cast<double>(stamp - lower->stamp) / (upper->stamp - lower->stamp);
      covariance = (1.0 - weight) * lower->covariance + weight * upper->covariance;
    }
    const auto base = lookup("base_footprint", stamp).transform.translation;
    const tracking::EgoCovariance ego{{base.x, base.y}, covariance, true};
    const auto reference = beam_transform(lookup("base_scan", stamp));
    auto beams = tracking::project_scan(view, scan.layout);
    std::vector<tracking::ProjectedBeam> points;
    points.reserve(beams.size());
    for (const auto & beam : beams) {
      const auto sample = scan.layout.beam_stamp(view.stamp, beam.index);
      const auto transform = beam.validity == tracking::RangeStatus::valid && sample != stamp ?
        beam_transform(lookup("base_scan", sample)) : reference;
      points.push_back(tracking::transform_beam(beam, transform));
    }
    const auto results = detector_.detect(points, view.angle_increment, scan.layout.seam_angle,
      map_ ? &*map_ : nullptr, ego);
    if (results.status != tracking::DetectionStatus::valid &&
      results.status != tracking::DetectionStatus::degraded)
    {
      return;
    }

    if (Steady::now() >= scan.deadline) {
      return;
    }
    Detections output;
    output.header.frame_id = "odom";
    output.header.stamp = rclcpp::Time(stamp, RCL_ROS_TIME);
    output.complete = results.status == tracking::DetectionStatus::valid;
    for (const auto & detection : results.detections) {
      auto & msg = output.detections.emplace_back();
      msg.position = {detection.centroid.x(), detection.centroid.y()};
      msg.covariance = {detection.covariance(0, 0), detection.covariance(0, 1),
        detection.covariance(1, 0), detection.covariance(1, 1)};
      msg.extent_xyxy = {detection.extent_min.x(), detection.extent_min.y(),
        detection.extent_max.x(), detection.extent_max.y()};
      msg.classification = static_cast<std::uint8_t>(detection.classification);
    }
    last_detection_ = stamp;
    output_->publish(output);
  }

  tf2_ros::Buffer transforms_;
  const bool instantaneous_;
  const tracking::Detector detector_;
  Eigen::Matrix2d map_rotation_{Eigen::Matrix2d::Identity()};
  Eigen::Vector2d map_offset_{Eigen::Vector2d::Zero()};
  std::optional<tracking::StaticMap> map_;
  std::deque<PoseCovariance> poses_;
  std::optional<WaitingScan> pending_;
  Nanoseconds last_scan_{0}, last_detection_{0};
  rclcpp::Publisher<Detections>::SharedPtr output_;
  rclcpp::Subscription<Scan>::SharedPtr scan_sub_;
  rclcpp::Subscription<Odom>::SharedPtr pose_sub_;
  rclcpp::Subscription<Grid>::SharedPtr map_sub_;
  rclcpp::TimerBase::SharedPtr retry_;
};

}  // namespace
}  // namespace cmr::tracking_ros

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<cmr::tracking_ros::DetectionNode>());
  rclcpp::shutdown();
  return 0;
}
