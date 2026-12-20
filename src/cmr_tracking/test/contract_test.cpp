#include "cmr_tracking/covariance.hpp"
#include "cmr_tracking/time_contract.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <random>
#include <set>

using namespace cmr::tracking;

TEST(P201, TimeBoundary)
{
  constexpr Nanoseconds now = 1'000'000'000;
  for (const auto age : {odom_max_age_ns, imu_max_age_ns}) {
    EXPECT_EQ(classify_measurement_stamp(now - age, now, {}, age), StampStatus::accepted);
    EXPECT_EQ(classify_measurement_stamp(now - age - 1, now, {}, age), StampStatus::stale);
    EXPECT_EQ(classify_measurement_stamp(now + future_tolerance_ns, now, {}, age),
      StampStatus::pending);
    EXPECT_EQ(classify_measurement_stamp(now + future_tolerance_ns + 1, now, {}, age),
      StampStatus::future);
    EXPECT_EQ(classify_measurement_stamp(now, now, now, age), StampStatus::duplicate);
    EXPECT_EQ(classify_measurement_stamp(now - 1, now, now, age), StampStatus::out_of_order);
    EXPECT_EQ(classify_measurement_stamp(-1, now, {}, age), StampStatus::invalid);
    EXPECT_EQ(classify_measurement_stamp(std::numeric_limits<Nanoseconds>::max(), now, {}, age),
      StampStatus::future);
  }
}

TEST(P201, CovarianceAvailability)
{
  Eigen::Matrix3d matrix = Eigen::Matrix3d::Zero();
  EXPECT_EQ(covariance_status(matrix, true), CovarianceStatus::unknown);
  matrix(0, 0) = -1.0;
  EXPECT_EQ(covariance_status(matrix, true), CovarianceStatus::unavailable);
  EXPECT_EQ(covariance_status(matrix), CovarianceStatus::invalid);
  matrix.setIdentity();
  EXPECT_EQ(covariance_status(matrix), CovarianceStatus::available);
  matrix(1, 1) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(covariance_status(matrix), CovarianceStatus::invalid);
  matrix.setIdentity();
  matrix(1, 0) = 0.1;
  EXPECT_EQ(covariance_status(matrix), CovarianceStatus::invalid);
  matrix(0, 1) = matrix(1, 0) = 2.0;
  EXPECT_EQ(covariance_status(matrix), CovarianceStatus::invalid);
  matrix = Eigen::Matrix3d::Identity() * std::numeric_limits<double>::max();
  EXPECT_EQ(covariance_status(matrix), CovarianceStatus::available);
}

TEST(P201, FrameTwist)
{
  const double pi_over_two = std::acos(0.0);
  const Eigen::Vector3d expected[] = {
    Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY(),
    -Eigen::Vector3d::UnitX(), -Eigen::Vector3d::UnitY()
  };
  for (int i = 0; i < 4; ++i) {
    const Eigen::Quaterniond rotation(Eigen::AngleAxisd(i * pi_over_two, Eigen::Vector3d::UnitZ()));
    const auto parent = express_twist_in_parent(rotation, Eigen::Vector3d::UnitX());
    EXPECT_TRUE(parent.isApprox(expected[i], 1e-10));
    EXPECT_TRUE(express_twist_in_parent(rotation.inverse(), parent)
      .isApprox(Eigen::Vector3d::UnitX(), 1e-10));
  }
}

TEST(P201, RandomTimestamp)
{
  for (unsigned seed = 0; seed < 30; ++seed) {
    SCOPED_TRACE(seed);
    std::mt19937 rng(seed);
    const auto max = std::numeric_limits<Nanoseconds>::max();
    const Nanoseconds origin = seed % 2 == 0 ? 0 : max - 1'000'000'000;
    std::set<Nanoseconds> oracle;
    std::optional<Nanoseconds> last;
    for (int event = 0; event < 1000; ++event) {
      const auto stamp = origin + static_cast<Nanoseconds>(rng() % 1000);
      const auto result = classify_measurement_stamp(stamp, origin + 1000, last, odom_max_age_ns);
      StampStatus expected = StampStatus::accepted;
      if (!oracle.empty() && stamp <= *oracle.rbegin()) {
        expected = stamp == *oracle.rbegin() ? StampStatus::duplicate : StampStatus::out_of_order;
      } else {
        oracle.insert(stamp);
      }
      ASSERT_EQ(result, expected) << event;
      if (result == StampStatus::accepted) {
        last = stamp;
      }
    }
  }
}
