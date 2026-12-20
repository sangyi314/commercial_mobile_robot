#pragma once

#include <optional>

#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>

namespace cmr::tracking_ros {

struct WheelImuModel {
  double wheel_vx_variance;
  double imu_wz_variance;
  double imu_wz_bias;
  double wheel_vy_variance{0.0};
};

std::optional<nav_msgs::msg::Odometry> wheel_odom(
  const nav_msgs::msg::Odometry & raw, const WheelImuModel & model);
std::optional<sensor_msgs::msg::Imu> angular_imu(
  const sensor_msgs::msg::Imu & raw, const WheelImuModel & model,
  const geometry_msgs::msg::Quaternion & base_from_imu);

}  // namespace cmr::tracking_ros
