#include "cmr_tracking_ros/input_adapter.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

#include <cmr_execution/ros_convert.hpp>
#include <cmr_tracking/time_contract.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

namespace cmr::tracking_ros {
namespace {

using namespace std::chrono_literals;
using tracking::Nanoseconds;
using tracking::StampStatus;
using cmr::execution::checked_stamp;
using Clock = rosgraph_msgs::msg::Clock;
using Odom = nav_msgs::msg::Odometry;
using Imu = sensor_msgs::msg::Imu;
using Tf = tf2_msgs::msg::TFMessage;
using Gid = std::array<std::uint8_t, RMW_GID_STORAGE_SIZE>;
using SteadyClock = std::chrono::steady_clock;

using Measurement = std::variant<Odom::ConstSharedPtr, Imu::ConstSharedPtr>;

struct Sample
{
  Measurement msg;
  Nanoseconds stamp;
  Nanoseconds ros;
  SteadyClock::time_point steady;
};

bool from(const std::optional<Gid> & gid, const rclcpp::MessageInfo & info)
{
  return gid && std::equal(gid->begin(), gid->end(), info.get_rmw_message_info().publisher_gid.data);
}

const char * reason(StampStatus status)
{
  switch (status) {
    case StampStatus::accepted: return "NONE";
    case StampStatus::stale: return "INPUT_STALE";
    case StampStatus::future:
    case StampStatus::pending: return "FUTURE_STAMP";
    case StampStatus::duplicate: return "DUPLICATE_STAMP";
    case StampStatus::out_of_order: return "OUT_OF_ORDER";
    case StampStatus::invalid: return "SCHEMA_INVALID";
  }
  return "SCHEMA_INVALID";
}

class SensorHealth final : public rclcpp::Node
{
public:
  SensorHealth()
  : Node("sensor_health"),
    source_name_(declare_parameter<std::string>("source_node", "execution_bridge")),
    source_namespace_(declare_parameter<std::string>("source_namespace", "/")),
    model_{declare_parameter("wheel_vx_variance", 0.0),
      declare_parameter("imu_wz_variance", 0.0), declare_parameter("imu_wz_bias", 0.0),
      declare_parameter("wheel_vy_variance", 0.0)}
  {
    const auto rpy = declare_parameter("imu_mount_rpy", std::vector<double>{});
    if (rpy.size() != 6 ||
      !std::all_of(rpy.begin(), rpy.end(), [](double x) {return std::isfinite(x);}))
    {
      throw std::runtime_error("Expected two fixed URDF rotations, base_joint and imu_joint");
    }
    tf2::Quaternion footprint_from_base, base_from_imu;
    footprint_from_base.setRPY(rpy[0], rpy[1], rpy[2]);
    base_from_imu.setRPY(rpy[3], rpy[4], rpy[5]);
    const auto rotation = (footprint_from_base * base_from_imu).normalized();
    imu_rotation_.x = rotation.x();
    imu_rotation_.y = rotation.y();
    imu_rotation_.z = rotation.z();
    imu_rotation_.w = rotation.w();

    const auto trace = declare_parameter<std::string>("trace_path", "");
    if (!trace.empty()) {
      if (!std::filesystem::path(trace).is_absolute() || std::filesystem::exists(trace)) {
        throw std::runtime_error("Expected an unused absolute P2 trace path");
      }
      trace_.open(trace);
      if (!trace_) {
        throw std::runtime_error("Could not open P2 input trace");
      }
      trace_ << "topic,stamp_ns,receive_ros_ns,receive_steady_ns,reason\n";
    }

    const auto qos = rclcpp::SensorDataQoS();
    wheel_pub_ = create_publisher<Odom>("wheel_odom", qos);
    imu_pub_ = create_publisher<Imu>("imu_validated", qos);
    filtered_pub_ = create_publisher<Odom>("odometry/filtered", rclcpp::QoS(5));
    clock_pub_ = create_publisher<Clock>("filter_clock", qos);
    clock_sub_ = create_subscription<Clock>("/clock", qos,
      [this](const Clock & msg, const rclcpp::MessageInfo & info) {receive_clock(msg, info);});
    wheel_sub_ = create_subscription<Odom>("/odom", qos,
      [this](Odom::ConstSharedPtr msg) {receive(msg, checked_stamp(msg->header.stamp));});
    imu_sub_ = create_subscription<Imu>("/imu", qos,
      [this](Imu::ConstSharedPtr msg) {receive(msg, checked_stamp(msg->header.stamp));});
    filter_sub_ = create_subscription<Odom>("filter_output_internal", qos,
      [this](const Odom & msg, const rclcpp::MessageInfo & info) {publish_filtered(msg, info);});

    if (declare_parameter("broadcast_tf", false)) {
      broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
      // Observe only a takeover conflict. No received transform enters the EKF.
      auto check_owner = [this](const Tf & msg, const rclcpp::MessageInfo & info) {
        if (!from(broadcaster_gid_, info) && std::any_of(msg.transforms.begin(),
          msg.transforms.end(), [](const auto & t) {return t.child_frame_id == "base_footprint";}))
        {
          throw std::runtime_error("Duplicate TF owner for base_footprint");
        }
      };
      tf_monitor_ = create_subscription<Tf>("/tf", rclcpp::QoS(100).best_effort(), check_owner);
      static_tf_monitor_ = create_subscription<Tf>("/tf_static",
        rclcpp::QoS(10).transient_local(), check_owner);
    }
    graph_timer_ = create_wall_timer(100ms, [this] {refresh_sources();});
  }

private:
  bool clock_running(SteadyClock::time_point now) const
  {
    return last_clock_ > 0 && clock_ready_ && now - clock_advanced_ < 300ms;
  }

  void receive_clock(const Clock & msg, const rclcpp::MessageInfo & info)
  {
    if (!clock_ready_ || !from(clock_owner_, info)) {
      return;
    }
    const auto stamp = checked_stamp(msg.clock);
    if (stamp < 0) {
      return;
    }
    if (stamp < last_clock_) {
      throw std::runtime_error("CLOCK_RESET: restart the estimation run");
    }
    if (stamp > last_clock_) {
      last_clock_ = stamp;
      clock_advanced_ = SteadyClock::now();
      clock_pub_->publish(msg);
      release_waiting(clock_advanced_);
    }
  }

  void receive(Measurement msg, Nanoseconds stamp)
  {
    const auto now = SteadyClock::now();
    if (!waiting_.empty()) {
      release_waiting(now);
    }
    if (!clock_running(now)) {
      return;
    }
    Sample sample{std::move(msg), stamp, last_clock_, now};
    if (stamp <= last_clock_ || stamp - last_clock_ > tracking::future_tolerance_ns) {
      send(sample);
      return;
    }

    const auto same_sensor = [&](const Sample & item) {return item.msg.index() == sample.msg.index();};
    if (std::count_if(waiting_.begin(), waiting_.end(), same_sensor) == 5) {
      const auto oldest = std::find_if(waiting_.begin(), waiting_.end(), same_sensor);
      record(*oldest, "CAPACITY");
      waiting_.erase(oldest);
    }
    waiting_.push_back(std::move(sample));
  }

  void release_waiting(SteadyClock::time_point now)
  {
    for (auto item = waiting_.begin(); item != waiting_.end();) {
      // Check the original steady deadline before accepting a late clock update.
      if (now - item->steady >= std::chrono::nanoseconds(tracking::future_tolerance_ns)) {
        record(*item, "FUTURE_STAMP");
      } else if (item->stamp > last_clock_ || !clock_running(now)) {
        ++item;
        continue;
      } else {
        send(*item);
      }
      item = waiting_.erase(item);
    }
  }

  void send(const Sample & sample)
  {
    const auto * odom = std::get_if<Odom::ConstSharedPtr>(&sample.msg);
    auto & last = odom ? last_wheel_ : last_imu_;
    const auto status = tracking::classify_measurement_stamp(
      sample.stamp, last_clock_, last, odom ? tracking::odom_max_age_ns : tracking::imu_max_age_ns);
    if (status != StampStatus::accepted) {
      record(sample, reason(status));
      return;
    }
    if (odom) {
      const auto converted = wheel_odom(**odom, model_);
      if (!converted) {
        record(sample, "INVALID_WHEEL");
        return;
      }
      wheel_pub_->publish(*converted);
    } else {
      const auto & imu = std::get<Imu::ConstSharedPtr>(sample.msg);
      const auto converted = angular_imu(*imu, model_, imu_rotation_);
      if (!converted) {
        record(sample, "INVALID_IMU");
        return;
      }
      imu_pub_->publish(*converted);
    }
    last = sample.stamp;
    record(sample, "NONE");
  }

  void publish_filtered(const Odom & msg, const rclcpp::MessageInfo & info)
  {
    const auto stamp = checked_stamp(msg.header.stamp);
    if (!filter_ready_ || !from(filter_owner_, info) || !clock_running(SteadyClock::now()) ||
      (broadcaster_ && !broadcaster_gid_) ||
      !last_wheel_ || !last_imu_ ||
      last_clock_ - *last_wheel_ > tracking::odom_max_age_ns ||
      last_clock_ - *last_imu_ > tracking::imu_max_age_ns ||
      stamp <= last_filtered_ || stamp > last_clock_ ||
      last_clock_ - stamp > tracking::odom_max_age_ns ||
      msg.header.frame_id != "odom" || msg.child_frame_id != "base_footprint")
    {
      return;
    }
    const auto & p = msg.pose.pose.position;
    const auto & q = msg.pose.pose.orientation;
    const double norm = tf2::Quaternion(q.x, q.y, q.z, q.w).length2();
    const auto finite = [](double x) {return std::isfinite(x);};
    const auto & v = msg.twist.twist.linear;
    const auto & w = msg.twist.twist.angular;
    if (!finite(p.x) || !finite(p.y) || !finite(p.z) || !finite(norm) ||
      std::abs(norm - 1.0) > 1e-3 ||
      !finite(v.x) || !finite(v.y) || !finite(v.z) || !finite(w.x) || !finite(w.y) || !finite(w.z) ||
      !std::all_of(msg.pose.covariance.begin(), msg.pose.covariance.end(), finite) ||
      !std::all_of(msg.twist.covariance.begin(), msg.twist.covariance.end(), finite))
    {
      return;
    }
    last_filtered_ = stamp;
    filtered_pub_->publish(msg);
    if (broadcaster_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header = msg.header;
      tf.child_frame_id = msg.child_frame_id;
      tf.transform.translation.x = p.x;
      tf.transform.translation.y = p.y;
      tf.transform.translation.z = p.z;
      tf.transform.rotation = q;
      broadcaster_->sendTransform(tf);
    }
  }

  bool check_source(const char * topic, const std::string & name,
    const std::string & ns, std::optional<Gid> & owner)
  {
    const auto endpoints = get_publishers_info_by_topic(topic);
    if (endpoints.size() != 1 || endpoints.front().node_name() != name ||
      endpoints.front().node_namespace() != ns)
    {
      return false;
    }
    const auto gid = endpoints.front().endpoint_gid();
    if (owner && *owner != gid) {
      throw std::runtime_error("Clock or EKF writer changed: restart the estimation run");
    }
    owner = gid;
    return true;
  }

  void refresh_sources()
  {
    clock_ready_ = check_source(
      clock_sub_->get_topic_name(), source_name_, source_namespace_, clock_owner_);
    filter_ready_ = check_source(
      filter_sub_->get_topic_name(), "ekf_filter_node", get_namespace(), filter_owner_);
    if (broadcaster_ && !broadcaster_gid_) {
      for (const auto & pub : get_publishers_info_by_topic("/tf")) {
        if (pub.node_name() == get_name() && pub.node_namespace() == get_namespace()) {
          broadcaster_gid_ = pub.endpoint_gid();
          break;
        }
      }
    }
    if (trace_.is_open()) {
      trace_.flush();
    }
  }

  void record(const Sample & sample, const char * result)
  {
    if (trace_.is_open()) {
      const auto topic = std::holds_alternative<Odom::ConstSharedPtr>(sample.msg) ? "/odom" : "/imu";
      trace_ << topic << ',' << sample.stamp << ',' << sample.ros << ','
             << std::chrono::duration_cast<std::chrono::nanoseconds>(
                  sample.steady.time_since_epoch()).count() << ',' << result << '\n';
    }
  }

  const std::string source_name_, source_namespace_;
  const WheelImuModel model_;
  geometry_msgs::msg::Quaternion imu_rotation_;
  bool clock_ready_{false}, filter_ready_{false};
  std::optional<Gid> clock_owner_, filter_owner_, broadcaster_gid_;
  SteadyClock::time_point clock_advanced_{};
  Nanoseconds last_clock_{0}, last_filtered_{0};
  std::optional<Nanoseconds> last_wheel_, last_imu_;
  std::deque<Sample> waiting_;
  std::ofstream trace_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Publisher<Odom>::SharedPtr wheel_pub_, filtered_pub_;
  rclcpp::Publisher<Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<Clock>::SharedPtr clock_pub_;
  rclcpp::Subscription<Odom>::SharedPtr wheel_sub_, filter_sub_;
  rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<Clock>::SharedPtr clock_sub_;
  rclcpp::Subscription<Tf>::SharedPtr tf_monitor_, static_tf_monitor_;
  rclcpp::TimerBase::SharedPtr graph_timer_;
};

}  // namespace
}  // namespace cmr::tracking_ros

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto logger = rclcpp::get_logger("sensor_health");
  try {
    rclcpp::spin(std::make_shared<cmr::tracking_ros::SensorHealth>());
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(logger, "%s", error.what());
    rclcpp::shutdown();
    return 2;
  }
}
