#include "cmr_tracking_ros/input_adapter.hpp"

#include <gtest/gtest.h>

using namespace cmr::tracking_ros;

TEST(InputAdapter, WheelRequiresFrameAndExplicitCovarianceModel)
{
  nav_msgs::msg::Odometry odom;
  odom.header.frame_id = "odom";
  odom.child_frame_id = "base_footprint";
  odom.header.stamp.sec = 42;
  odom.twist.twist.linear.x = 0.16;
  const auto result = wheel_odom(odom, {0.001, 0.0001, 0.0});
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->header, odom.header);
  EXPECT_DOUBLE_EQ(result->twist.twist.linear.x, 0.16);
  EXPECT_DOUBLE_EQ(result->twist.covariance[0], 0.001);
  EXPECT_DOUBLE_EQ(odom.twist.covariance[0], 0.0);
  odom.child_frame_id = "odom";
  EXPECT_FALSE(wheel_odom(odom, {0.001, 0.0001, 0.0}));
}

TEST(InputAdapter, ImuConvertsOnlyAvailableAngularVelocity)
{
  sensor_msgs::msg::Imu imu;
  imu.header.frame_id = "imu_link";
  imu.angular_velocity.z = 0.4;
  geometry_msgs::msg::Quaternion identity;
  identity.w = 1.0;
  const auto result = angular_imu(imu, {0.001, 0.0001, 0.1}, identity);
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(result->header.frame_id, "base_footprint");
  EXPECT_NEAR(result->angular_velocity.z, 0.3, 1e-10);
  EXPECT_DOUBLE_EQ(result->angular_velocity_covariance[8], 0.0001);
  EXPECT_DOUBLE_EQ(result->orientation_covariance[0], -1.0);
  EXPECT_DOUBLE_EQ(result->linear_acceleration_covariance[0], -1.0);
  imu.angular_velocity_covariance[0] = -1.0;
  EXPECT_FALSE(angular_imu(imu, {0.001, 0.0001, 0.1}, identity));
}

TEST(InputAdapter, LateralConstraintRequiresZeroAndRetainsLongitudinalCovariance)
{
  nav_msgs::msg::Odometry odom;
  odom.header.frame_id = "odom";
  odom.child_frame_id = "base_footprint";
  odom.twist.covariance[0] = 0.002;
  odom.twist.covariance[1] = odom.twist.covariance[6] = 0.001;
  odom.twist.covariance[7] = 0.003;
  const auto result = wheel_odom(odom, {0.001, 0.0001, 0.0, 0.00002});
  ASSERT_TRUE(result);
  EXPECT_DOUBLE_EQ(result->twist.covariance[0], 0.002);
  EXPECT_DOUBLE_EQ(result->twist.covariance[7], 0.00002);
  EXPECT_DOUBLE_EQ(result->twist.covariance[1], 0.0);
  EXPECT_DOUBLE_EQ(result->twist.covariance[6], 0.0);
  odom.twist.twist.linear.y = 0.1;
  EXPECT_FALSE(wheel_odom(odom, {0.001, 0.0001, 0.0, 0.00002}));
  EXPECT_TRUE(wheel_odom(odom, {0.001, 0.0001, 0.0}));
}
