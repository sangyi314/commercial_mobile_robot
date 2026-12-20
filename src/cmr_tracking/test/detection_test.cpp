#include "cmr_tracking/detection.hpp"

#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>
#include <random>
#include <vector>

namespace cmr::tracking {
namespace {

constexpr Nanoseconds start_stamp = 3'000'000'000;
constexpr double pi = 3.14159265358979323846;
constexpr float nan = std::numeric_limits<float>::quiet_NaN();

ScanView scan(const std::vector<float> & ranges, double step, double time_increment = 0.0)
{
  return {start_stamp, 0.0, ranges.size() > 1 ? (ranges.size() - 1) * step : 0.0,
    step, 0.05, 20.0, time_increment == 0.0 ? 0.0 : 0.20, time_increment, ranges};
}

ProjectedBeam point(std::uint32_t i, const Eigen::Vector2d & coords, double range = 1.0)
{
  auto beam = transform_beam({i, RangeStatus::valid, range, {1.0, 0.0}}, {});
  beam.odom = beam.map = coords;
  return beam;
}

ProjectedBeam missing(std::uint32_t i)
{
  return {{i, RangeStatus::nonfinite, 0.0}};
}

StaticMap free_map()
{
  return StaticMap({40, 40, 0.5, {-10.0, -10.0}, 0.0, std::vector<std::int8_t>(1600, 0)});
}

EgoCovariance ego(bool approximate = false)
{
  return {{0.0, 0.0}, 0.002 * Eigen::Matrix3d::Identity(), approximate};
}

std::vector<ProjectedBeam> projected(const ScanView & view)
{
  std::vector<ProjectedBeam> result;
  for (const auto & b : project_scan(view, validate_scan(view, true))) {
    result.push_back(transform_beam(b, {}));
  }
  return result;
}

void expect_point(const Eigen::Vector2d & actual, double x, double y, double tolerance = 1e-10)
{
  EXPECT_NEAR(actual.x(), x, tolerance);
  EXPECT_NEAR(actual.y(), y, tolerance);
}

TEST(P202, PolarGeometry)
{
  for (const auto range : {0.1, 1.0, 8.5}) {
    expect_point(polar_to_cartesian(range, 0.0), range, 0.0);
    expect_point(polar_to_cartesian(range, pi / 2), 0.0, range);
    expect_point(polar_to_cartesian(range, pi), -range, 0.0);
    expect_point(polar_to_cartesian(range, -pi), -range, 0.0);
  }
  const std::vector<float> ranges{1, 2, 3};
  const auto view = scan(ranges, -0.3);
  const auto beams = project_scan(view, validate_scan(view, true));
  ASSERT_EQ(beams.size(), 3U);
  EXPECT_EQ(beams[2].index, 2U);
  EXPECT_LT(beams[2].radial.y(), 0.0);
}

TEST(P202, ClusterBoundary)
{
  const Clusterer clusterer({});
  constexpr double angle_gap = 0.01;
  for (const double range : {0.25, 1.0, 4.0, 8.0}) {
    // Exact tie uses the same mathematical boundary on the chosen wire scale.
    const double boundary = 0.08 + (3.0 * std::sin(angle_gap / 2.0)) * range;
    for (const double offset : {-1e-7, 0.0, 1e-7}) {
      std::vector<ProjectedBeam> points;
      for (std::uint32_t i = 0; i < 6; ++i) {
        points.push_back(point(i, {i < 3 ? 0.0 : boundary + offset, 0.0}, range));
      }
      const auto result = clusterer.cluster(points, angle_gap, -1);
      ASSERT_EQ(result.groups.size(), offset > 0.0 ? 2U : 1U);
      EXPECT_EQ(result.groups[0].size, offset > 0.0 ? 3U : 6U);
    }
  }
}

TEST(P202, InvalidRange)
{
  const std::vector<float> ranges{1.0F, 1.0F, 1.0F, nan, 1.0F, 1.0F, 1.0F,
    std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity(),
    -1.0F, 0.01F, 21.0F, 0.05F, 20.0F};
  const auto view = scan(ranges, 0.001);
  const auto projection = projected(view);
  ASSERT_EQ(projection.size(), ranges.size());
  for (std::size_t i = 0; i < projection.size(); ++i) {
    EXPECT_EQ(projection[i].sample.index, i);
    EXPECT_TRUE(projection[i].odom.allFinite());
  }
  const auto groups = Clusterer({}).cluster(projection, 0.001, -1.0);
  ASSERT_EQ(groups.groups.size(), 2U);
  EXPECT_EQ(groups.groups[0].beams.last, 2U);
  EXPECT_EQ(groups.groups[1].beams.first, 4U);
  EXPECT_EQ(groups.nonfinite_ranges, 3U);
  EXPECT_EQ(groups.outside_limits, 3U);
  EXPECT_EQ(projection.back().sample.validity, RangeStatus::valid);
  EXPECT_EQ(projection[12].sample.validity, RangeStatus::valid);

  auto bad_increment = scan(ranges, 0.0);
  EXPECT_EQ(validate_scan(bad_increment, true).status, ScanStatus::geometry);
  auto invalid_angle = view;
  invalid_angle.angle_max = 1.0;
  EXPECT_EQ(validate_scan(invalid_angle, true).status, ScanStatus::geometry);

  const std::vector<float> empty;
  const std::vector<float> one{1.0F};
  EXPECT_TRUE(projected(scan(empty, 0.0)).empty());
  EXPECT_EQ(validate_scan(scan(empty, 0.0), true).status, ScanStatus::valid);
  EXPECT_EQ(projected(scan(one, 0.0)).size(), 1U);
  EXPECT_EQ(validate_scan(scan(one, 0.0), false).status, ScanStatus::timing);
}

TEST(P202, MinLargeCapacity)
{
  const Clusterer clusterer({});
  for (unsigned repetition = 0; repetition < 3; ++repetition) {
    for (std::uint32_t size = 1; size <= 3; ++size) {
      std::vector<ProjectedBeam> points;
      for (std::uint32_t i = 0; i < size; ++i) {
        points.push_back(point(i, {double(repetition), 0.01 * i}));
      }
      const auto result = clusterer.cluster(points, 0.0, -1.0);
      EXPECT_EQ(result.groups.size(), size == 3 ? 1U : 0U);
      ASSERT_EQ(result.below_minimum.size(), size == 3 ? 0U : 1U);
      if (size < 3) {
        EXPECT_EQ(result.below_minimum.front().last, size - 1);
      }
    }
    const std::vector<float> wall(4096, 1.0F + repetition * 0.1F);
    const auto input = scan(wall, 0.001);
    const auto result = clusterer.cluster(projected(input), 0.001, -1);
    ASSERT_EQ(result.groups.size(), 1U);
    EXPECT_EQ(result.large_clusters, 1U);
    EXPECT_EQ(result.groups.front().size, 4096U);
    EXPECT_FALSE(result.over_capacity);
    const std::vector<float> overfull(4097, 1.0F);
    EXPECT_EQ(validate_scan(scan(overfull, 0.001), true).status, ScanStatus::capacity);

    for (const std::uint32_t segments : {128, 129}) {
      std::vector<ProjectedBeam> points;
      for (std::uint32_t i = 0; i < 4 * segments; ++i) {
        points.push_back(i % 4 == 3 ? missing(i) : point(i, {double(repetition), 0.01 * i}));
      }
      const auto limited = clusterer.cluster(points, 0.001, -1);
      EXPECT_EQ(limited.candidate_count, segments);
      EXPECT_EQ(limited.over_capacity, segments == 129);
      EXPECT_EQ(limited.groups.size(), segments == 129 ? 0U : 128U);
    }
  }
}

TEST(P202, Wraparound)
{
  const Clusterer clusterer({});
  const std::vector<float> ranges(360, 1.0F);
  for (const auto step : {2.0 * pi / 360, 1.5 * pi / 359}) {
    const auto view = scan(ranges, step);
    const auto layout = validate_scan(view, true);
    ASSERT_EQ(layout.status, ScanStatus::valid);
    for (const auto gap : {0.02, 0.10, 0.15}) {
      std::vector<ProjectedBeam> points;
      for (std::uint32_t i = 0; i < ranges.size(); ++i) {
        points.push_back(i < 3 ? point(i, {0.0, 0.0}) : i >= 357 ?
          point(i, {gap, 0.0}) : missing(i));
      }
      const auto result = clusterer.cluster(points, step, layout.seam_angle);
      const bool wraps = step == 2.0 * pi / 360 && gap < 0.15;
      ASSERT_EQ(result.groups.size(), wraps ? 1U : 2U);
      if (wraps) {
        EXPECT_EQ(result.groups[0].beams.first, 357U);
        EXPECT_EQ(result.groups[0].beams.last, 2U);
        EXPECT_EQ(result.groups[0].size, 6U);
        EXPECT_EQ(result.groups[0].index(4, 360), 1U);
      }
    }
  }
  const std::vector<float> duplicate_endpoint(361, 1.0F);
  EXPECT_NEAR(validate_scan(scan(duplicate_endpoint, full_turn / 360), true).seam_angle, 0.0, 1e-12);
}

TEST(P202, CentroidExtent)
{
  const std::array<Eigen::Vector2d, 3> initial{{{0, 0}, {2, 0}, {1, 3}}};
  const std::array<Eigen::Matrix2d, 3> rotations{
    Eigen::Matrix2d::Identity(), Eigen::Matrix2d::Identity(),
    (Eigen::Matrix2d() << 0, -1, 1, 0).finished()};
  const std::array<Eigen::Vector2d, 3> offsets{{{0, 0}, {2, -4}, {0, 0}}};
  const double expected[3][6] = {{1, 1, 0, 0, 2, 3}, {3, -3, 2, -4, 4, -1},
    {-1, 1, -3, 0, 0, 2}};
  for (std::size_t trial = 0; trial < rotations.size(); ++trial) {
    std::vector<ProjectedBeam> points;
    for (std::uint32_t i = 0; i < initial.size(); ++i) {
      points.push_back(point(i, offsets[trial] + rotations[trial] * initial[i]));
    }
    const auto detection = make_detection(1, {{0, 2}, 3}, points, Classification::unknown, ego(), {});
    ASSERT_TRUE(detection);
    const auto & e = expected[trial];
    expect_point(detection->centroid, e[0], e[1]);
    expect_point(detection->extent_min, e[2], e[3]);
    expect_point(detection->extent_max, e[4], e[5]);
    EXPECT_NE(detection->extent_max.x() - detection->extent_min.x(), detection->covariance(0, 0));
  }
}

TEST(P202, EgoTransform)
{
  const std::vector<float> ranges{1.0F, 1.0F, 1.0F};
  const auto timed = scan(ranges, 0.01, 0.025);
  const auto layout = validate_scan(timed, false);
  ASSERT_EQ(layout.mode, TimingMode::per_beam);
  EXPECT_EQ(layout.end, start_stamp + 50'000'000);
  for (std::size_t i = 0; i < ranges.size(); ++i) {
    EXPECT_EQ(layout.beam_stamp(start_stamp, i), start_stamp + 25'000'000 * static_cast<Nanoseconds>(i));
  }
  auto no_qualified_timing = timed;
  no_qualified_timing.time_increment = 0.0;
  EXPECT_EQ(validate_scan(no_qualified_timing, true).status, ScanStatus::timing);
  auto overflow = timed;
  overflow.stamp = std::numeric_limits<Nanoseconds>::max() - 1;
  EXPECT_EQ(validate_scan(overflow, true).status, ScanStatus::timing);
  const std::array<Eigen::Matrix2d, 3> rotations{
    Eigen::Matrix2d::Identity(), (Eigen::Matrix2d() << 0, -1, 1, 0).finished(),
    -Eigen::Matrix2d::Identity()};
  const double laser_points[3][3][2] = {
    {{2, 1}, {1, 1}, {0, 1}}, {{1, -2}, {1, -1}, {1, 0}},
    {{-2, -1}, {-1, -1}, {0, -1}}};
  for (std::size_t variant = 0; variant < rotations.size(); ++variant) {
    for (std::uint32_t beam = 0; beam < 3; ++beam) {
      const auto & p = laser_points[variant][beam];
      const Eigen::Vector2d input(p[0], p[1]);
      BeamTransform transform;
      transform.odom_offset = {beam, 0.0};
      transform.odom_from_scan = rotations[variant];
      transform.map_offset = {-5.0, 2.0};
      const auto measured = transform_beam({beam, RangeStatus::valid,
        input.norm(), input.normalized()}, transform);
      expect_point(measured.odom, 2, 1);
      expect_point(measured.map, -3, 3);
    }
  }
}

TEST(P202, MapUnknown)
{
  Grid grid{10, 10, 0.05, {2.0, -1.0}, pi / 2, std::vector<std::int8_t>(100, 0)};
  const std::array<std::array<int, 2>, 5> walls{{{2, 2}, {3, 2}, {4, 2}, {3, 3}, {8, 7}}};
  for (const auto & xy : walls) {
    grid.cells[xy[1] * 10 + xy[0]] = 65;
  }
  grid.cells[6 * 10 + 3] = -1;
  grid.cells[1 * 10 + 1] = 64;
  const StaticMap map(grid);
  const auto world = [](double x, double y) {return Eigen::Vector2d(2.0 - y, -1.0 + x);};
  for (const auto & query : std::array<Eigen::Vector2d, 6>{
      Eigen::Vector2d(0.125, 0.125), {0.075, 0.075}, {0.175, 0.325},
      {-0.00001, 0.12}, {0.49, 0.49}, {0.45, 0.07}})
  {
    const bool known = query.x() >= 0 && query != Eigen::Vector2d(0.175, 0.325);
    const auto cell = map.inspect(world(query.x(), query.y()), 2.0);
    EXPECT_EQ(cell.known, known);
    if (known) {
      double independent = std::numeric_limits<double>::infinity();
      for (const auto & wall : walls) {
        independent = std::min(independent, std::hypot(
            query.x() - 0.05 * (wall[0] + 0.5), query.y() - 0.05 * (wall[1] + 0.5)));
      }
      EXPECT_NEAR(cell.distance, independent, 1e-12);
    }
  }

  std::vector<ProjectedBeam> cluster{
    point(0, world(0.125, 0.125)),
    point(1, world(0.175, 0.125)),
    point(2, world(0.225, 0.125))};
  const Cluster group{{0, 2}, 3};
  EXPECT_EQ(classify_background(map, group, cluster, {}), Classification::static_supported);
  auto possible_overlap = group;
  possible_overlap.flags = possible_merge;
  EXPECT_EQ(classify_background(map, possible_overlap, cluster, {}), Classification::unknown);
  cluster[2].map = world(0.175, 0.325);
  EXPECT_EQ(classify_background(map, group, cluster, {}), Classification::unknown);
  cluster[2].map = world(0.22, 0.38);
  EXPECT_EQ(classify_background(map, group, cluster, {}), Classification::unknown);
  for (auto & b : cluster) {
    b.map = world(0.02, 0.38);
  }
  EXPECT_EQ(classify_background(map, group, cluster, {}), Classification::potential_dynamic);
}

TEST(P202, MeasurementCov)
{
  for (const double range_variance : {0.001, 0.003, 0.006, 0.012}) {
    for (const double yaw : {0.0, pi / 2, pi}) {
      for (const double common : {0.001, 0.040}) {
        NoiseModel model{std::sqrt(range_variance), 0.04, 0.08, 0.03};
        BeamTransform transform;
        const Eigen::Matrix2d orientation = Eigen::Rotation2Dd(yaw).toRotationMatrix();
        transform.odom_from_scan = orientation;
        EgoCovariance pose{{0, 0}, Eigen::Vector3d(common, common * 2, 0.0003).asDiagonal(), true};
        const std::vector<ProjectedBeam> points{
          transform_beam({0, RangeStatus::valid, 2.0, {1, 0}}, transform),
          transform_beam({1, RangeStatus::valid, 2.0, {1, 0}}, transform),
          transform_beam({2, RangeStatus::valid, 2.0, {1, 0}}, transform)};
        const auto measurement = make_detection(1, {{0, 2}, 3}, points,
          Classification::potential_dynamic, pose, model);
        ASSERT_TRUE(measurement);
        const bool rotated = yaw == pi / 2;
        const double radial_term = range_variance / 3.0;
        const double tangent_term = (0.08 * 0.08) / 3.0 + 4.0 * 0.0003;
        EXPECT_NEAR(measurement->covariance(0, 0), common + 0.0009 +
          (rotated ? tangent_term : radial_term), 1e-12);
        EXPECT_NEAR(measurement->covariance(1, 1), 2 * common + 0.0009 +
          (rotated ? radial_term : tangent_term), 1e-12);
        EXPECT_NEAR(measurement->covariance(0, 1), 0, 1e-12);
        EXPECT_NE(measurement->quality_flags & ego_cov_approx, 0U);

        auto partial = make_detection(1, {{0, 2}, 3, partial_visibility}, points,
          Classification::potential_dynamic, pose, model);
        ASSERT_TRUE(partial);
        EXPECT_NEAR(partial->covariance(0, 0) - measurement->covariance(0, 0), 0.0064, 1e-12);
        const std::vector<ProjectedBeam> repeated(30, points.front());
        const auto many = make_detection(1, {{0, 29}, 30}, repeated,
          Classification::potential_dynamic, pose, model);
        ASSERT_TRUE(many);
        const double independent = rotated ? 0.08 * 0.08 : range_variance;
        EXPECT_NEAR(measurement->covariance(0, 0) - many->covariance(0, 0),
          independent * (1.0 / 3.0 - 1.0 / 30.0), 1e-12);
      }
    }
  }
  const Detector detector({}, {}, {});
  const auto map = free_map();
  const std::vector<float> ranges(10, 1.0F);
  auto bad_ego = ego();
  bad_ego.xy_yaw(0, 0) = -1.0;
  EXPECT_EQ(detector.detect(projected(scan(ranges, 0.01)), 0.01, -1, &map, bad_ego).status,
    DetectionStatus::invalid_covariance);
  bad_ego.xy_yaw.setZero();
  EXPECT_EQ(detector.detect(projected(scan(ranges, 0.01)), 0.01, -1, &map, bad_ego).status,
    DetectionStatus::invalid_covariance);
}

TEST(P202, FixedSeeds)
{
  const Detector detector({}, {}, {});
  const auto map = free_map();
  constexpr double step = 0.003;
  for (unsigned seed = 0; seed < 30; ++seed) {
    std::mt19937 random(seed);
    for (unsigned frame = 0; frame < 1000; ++frame) {
      std::vector<float> ranges;
      std::vector<std::array<double, 4>> truth;
      const unsigned groups = 1 + random() % 5;
      for (unsigned group = 0; group < groups; ++group) {
        const unsigned length = 3 + random() % 27;
        const double x = 0.3 + (random() % 700) * 0.01;
        const auto start = ranges.size();
        double y_sum = 0.0;
        for (unsigned i = 0; i < length; ++i) {
          // Intersect rays with a known plane x=constant. Oracle centroid
          // uses the analytic plane intersection, independent of output.
          const double angle = ranges.size() * step;
          ranges.push_back(x / std::cos(angle));
          y_sum += x * std::tan(angle);
        }
        truth.push_back({x, y_sum / length, static_cast<double>(start), static_cast<double>(length)});
        ranges.push_back(nan);
      }
      const auto view = scan(ranges, step);
      const auto beams = projected(view);
      const auto first = detector.detect(beams, step, -1, &map, ego());
      const auto repeat = detector.detect(beams, step, -1, &map, ego());
      SCOPED_TRACE(seed);
      SCOPED_TRACE(frame);
      ASSERT_EQ(first.status, DetectionStatus::valid);
      ASSERT_EQ(first.detections.size(), truth.size());
      ASSERT_EQ(repeat.detections.size(), first.detections.size());
      for (std::size_t i = 0; i < truth.size(); ++i) {
        const auto & a = first.detections[i];
        const auto & b = repeat.detections[i];
        EXPECT_EQ(a.id, i + 1);
        expect_point(a.centroid, truth[i][0], truth[i][1], 2e-6);
        EXPECT_EQ(a.beams.first, truth[i][2]);
        EXPECT_EQ(a.point_count, truth[i][3]);
        EXPECT_EQ(a.centroid, b.centroid);
        EXPECT_EQ(a.covariance, b.covariance);
        EXPECT_EQ(a.extent_min, b.extent_min);
        EXPECT_EQ(a.extent_max, b.extent_max);
        EXPECT_EQ(a.classification, b.classification);
        EXPECT_EQ(a.quality_flags, b.quality_flags);
      }
    }
  }
}

}  // namespace
}  // namespace cmr::tracking
