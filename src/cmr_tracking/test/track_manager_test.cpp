#include "cmr_tracking/track_manager.hpp"

#include <gtest/gtest.h>

#include <cmath>

namespace cmr::tracking {
namespace {

constexpr Nanoseconds second = 1'000'000'000;
constexpr Nanoseconds ms = 1'000'000;

Detection point(std::uint32_t id = 1, double x = 0.0, double extent = 0.01)
{
  return {id, {x, 0.0}, {x - extent, -extent}, {x + extent, extent},
    0.01 * Eigen::Matrix2d::Identity(), 5, {0, 4}, Classification::potential_dynamic, 0};
}

DetectionFrame frame(Nanoseconds time, std::vector<Detection> detections = {point()})
{
  return {time, std::move(detections)};
}

void expect_equal(const TrackSnapshot & first, const TrackSnapshot & other)
{
  EXPECT_EQ(first.reference_time, other.reference_time);
  ASSERT_EQ(first.tracks.size(), other.tracks.size());
  for (std::size_t i = 0; i < first.tracks.size(); ++i) {
    const auto & a = first.tracks[i];
    const auto & b = other.tracks[i];
    EXPECT_EQ(a.id, b.id);
    EXPECT_EQ(a.filter.x, b.filter.x);
    EXPECT_EQ(a.filter.covariance, b.filter.covariance);
    EXPECT_EQ(a.filter.reference_time, b.filter.reference_time);
    EXPECT_EQ(a.last_observed, b.last_observed);
    EXPECT_EQ(a.recent_hits, b.recent_hits);
    EXPECT_EQ(a.lifecycle, b.lifecycle);
  }
}

TEST(P203, Lifecycle)
{
  TrackManager manager;
  // Hit, miss, hit, miss, hit. A miss immediately after confirmation coasts.
  for (std::uint64_t scan = 1; scan <= 6; ++scan) {
    const auto stamp = second + static_cast<Nanoseconds>(scan - 1) * 100 * ms;
    const bool hit = scan % 2 == 1;
    ASSERT_TRUE(manager.step(frame(stamp, hit ? std::vector<Detection>{point()} :
      std::vector<Detection>{})).committed());
    const auto view = manager.snapshot(stamp);
    ASSERT_TRUE(view);
    ASSERT_EQ(view->tracks.size(), 1U);
    const auto & track = view->tracks[0];
    EXPECT_EQ(track.observation_age(), hit ? 0 : 100 * ms);
    EXPECT_EQ(track.recent_hits.count(), (std::array{1U, 1U, 2U, 2U, 3U, 2U})[scan - 1]);
    EXPECT_EQ(track.lifecycle, scan < 5 ? Lifecycle::tentative :
      (hit ? Lifecycle::confirmed : Lifecycle::coasting));
    EXPECT_EQ(track.age_eligible(), scan >= 5);
    EXPECT_EQ(track.id, 1U);
  }
  ASSERT_TRUE(manager.step(frame(1600 * ms)).committed());
  ASSERT_TRUE(manager.step(frame(1700 * ms, {})).committed());
  const auto reacquired = manager.snapshot(1600 * ms);
  EXPECT_FALSE(reacquired);
  const auto age_boundary = manager.snapshot(2600 * ms);
  ASSERT_TRUE(age_boundary);
  ASSERT_EQ(age_boundary->tracks.size(), 1U);
  EXPECT_EQ(age_boundary->tracks[0].observation_age(), second);
  EXPECT_FALSE(age_boundary->tracks[0].age_eligible());
  EXPECT_TRUE(manager.snapshot(2600 * ms - 1)->tracks[0].age_eligible());

  const auto last_valid = manager.snapshot(3600 * ms);
  ASSERT_TRUE(last_valid);
  EXPECT_EQ(last_valid->tracks.size(), 1U);
  const auto beyond = manager.snapshot(3600 * ms + 1);
  ASSERT_TRUE(beyond);
  EXPECT_TRUE(beyond->tracks.empty());
  const auto rebirth = manager.step(frame(3601 * ms));
  ASSERT_TRUE(rebirth.committed());
  const auto new_view = manager.snapshot(3601 * ms);
  ASSERT_EQ(new_view->tracks.size(), 1U);
  EXPECT_EQ(new_view->tracks[0].id, 2U);

  // Two old hits outside the latest five frames cannot confirm a tentative track.
  TrackManager window;
  for (std::uint64_t scan = 1; scan <= 7; ++scan) {
    const bool hit = scan == 1 || scan == 2 || scan == 7;
    ASSERT_TRUE(window.step(frame(scan * 100 * ms, hit ? std::vector<Detection>{point()} :
      std::vector<Detection>{})).committed());
  }
  const auto tentative = window.snapshot(1100 * ms);
  ASSERT_EQ(tentative->tracks.size(), 1U);
  EXPECT_EQ(tentative->tracks[0].lifecycle, Lifecycle::tentative);
  EXPECT_FALSE(tentative->tracks[0].age_eligible());
  ASSERT_TRUE(window.step(frame(1100 * ms + 1)).committed());
  EXPECT_EQ(window.snapshot(1100 * ms + 1)->tracks[0].id, 2U);

  TrackManager qualification;
  auto known_wall = point(1);
  known_wall.classification = Classification::static_supported;
  auto unknown = point(2);
  unknown.classification = Classification::unknown;
  ASSERT_TRUE(qualification.step(frame(second, {known_wall, unknown})).committed());
  ASSERT_EQ(qualification.snapshot(second)->tracks.size(), 1U);
  const auto partly_bad = point(1);
  auto wrong_covariance = partly_bad;
  wrong_covariance.covariance(0, 0) = -1.0;
  const auto degraded = qualification.step(frame(second + ms, {wrong_covariance}));
  ASSERT_TRUE(degraded.committed());
  EXPECT_EQ(degraded.status, TrackStatus::invalid_measurement);
  ASSERT_EQ(degraded.dropped_detections, std::vector<std::uint32_t>{1});
  const auto degraded_view = qualification.snapshot(second + ms);
  EXPECT_EQ(degraded_view->tracks[0].last_observed, second);
  EXPECT_TRUE(degraded_view->tracks[0].recent_hits.test(0));

  TrackManager capacity;
  std::vector<Detection> numerous;
  for (std::uint32_t id = 1; id <= max_tracks; ++id) {
    numerous.push_back(point(id, id * 5.0));
  }
  ASSERT_TRUE(capacity.step(frame(second, numerous)).committed());
  const auto full = capacity.snapshot(second);
  numerous.push_back(point(max_tracks + 1, (max_tracks + 1) * 5.0));
  EXPECT_EQ(capacity.step(frame(second + ms, numerous)).status, TrackStatus::capacity);
  expect_equal(*full, *capacity.snapshot(second));
}

TEST(P203, OutOfOrder)
{
  TrackManager manager;
  ASSERT_TRUE(manager.step(frame(10 * second)).committed());
  const auto stamp = 10200 * ms;
  ASSERT_TRUE(manager.step(frame(stamp)).committed());
  const auto before = manager.snapshot(stamp);
  ASSERT_TRUE(before);
  EXPECT_EQ(manager.step(frame(10100 * ms)).status, TrackStatus::out_of_order);
  EXPECT_EQ(manager.step(frame(stamp)).status, TrackStatus::duplicate_stamp);
  EXPECT_EQ(manager.step(frame(stamp + 1, {point(), point()})).status,
    TrackStatus::invalid_frame);
  expect_equal(*before, *manager.snapshot(stamp));
}

TEST(P203, TimerIsolation)
{
  for (Nanoseconds publish_at : {10300 * ms, 11000 * ms, 13000 * ms}) {
    TrackManager timed;
    TrackManager control;
    for (auto * manager : {&timed, &control}) {
      ASSERT_TRUE(manager->step(frame(10 * second)).committed());
      ASSERT_TRUE(manager->step(frame(10200 * ms, {point(3, 0.05)})).committed());
    }
    const auto before = timed.snapshot(10200 * ms);
    ASSERT_TRUE(timed.snapshot(publish_at));
    ASSERT_EQ(timed.reference_time(), 10200 * ms);
    expect_equal(*before, *timed.snapshot(10200 * ms));
    const auto next = frame(10250 * ms, {point(1, 0.06)});
    ASSERT_TRUE(timed.step(next).committed());
    ASSERT_TRUE(control.step(next).committed());
    auto expected = control.snapshot(next.reference_time);
    expect_equal(*expected, *timed.snapshot(next.reference_time));
  }
}

TEST(P203, PublishedExpiryIsFinal)
{
  TrackManager manager;
  for (const auto stamp : {second, 1100 * ms, 1200 * ms}) {
    ASSERT_TRUE(manager.step(frame(stamp)).committed());
  }
  const auto before = manager.snapshot(3200 * ms);
  ASSERT_EQ(before->tracks.size(), 1U);
  EXPECT_EQ(before->tracks.front().lifecycle, Lifecycle::confirmed);
  ASSERT_TRUE(manager.snapshot(3200 * ms + 1)->tracks.empty());
  manager.expire_tracks(3200 * ms + 1);
  EXPECT_EQ(manager.reference_time(), 1200 * ms);

  const auto late = 3199 * ms;
  ASSERT_TRUE(manager.step(frame(late)).committed());
  const auto after = manager.snapshot(late);
  ASSERT_EQ(after->tracks.size(), 1U);
  EXPECT_GT(after->tracks.front().id, before->tracks.front().id);
  EXPECT_EQ(after->tracks.front().lifecycle, Lifecycle::tentative);
}

TEST(P203, DeferredBirth)
{
  TrackManager manager;
  for (std::uint64_t scan = 1; scan <= 3; ++scan) {
    ASSERT_TRUE(manager.step(frame(scan * 100 * ms,
      {point(1, -0.10), point(2, 0.10)})).committed());
  }
  for (std::uint32_t scan = 4; scan <= 8; ++scan) {
    // Each scan changes its local detection identity.
    const auto stamp = scan * 100 * ms;
    const auto update = manager.step(frame(stamp, {point(scan, 0.0, 0.2)}));
    ASSERT_TRUE(update.committed());
    ASSERT_EQ(update.candidates.size(), 2U);
    for (const auto & pair : update.candidates) {
      EXPECT_TRUE(pair.ambiguous);
      EXPECT_FALSE(pair.matched);
    }
    const auto view = manager.snapshot(stamp);
    ASSERT_EQ(view->tracks.size(), 2U);
    for (const auto & track : view->tracks) {
      EXPECT_EQ(track.lifecycle, Lifecycle::coasting);
      EXPECT_EQ(track.last_observed, 300 * ms);
    }
  }
}


TEST(P203, Crossing)
{
  for (unsigned seed = 0; seed < 10; ++seed) {
    TrackManager manager;
    std::array<std::uint64_t, 2> identity{};
    for (std::uint32_t scan = 1; scan <= 150; ++scan) {
      const auto stamp = scan * (200 * ms);
      const double travel = 0.50 * std::sin(0.10 * scan + 0.23 * seed);
      auto first = point(scan % 2 == 0 ? 1 : 2, travel);
      auto other = point(3 - first.id, -travel);
      first.centroid.y() = first.extent_min.y() = first.extent_max.y() = -0.34;
      other.centroid.y() = other.extent_min.y() = other.extent_max.y() = 0.34;
      const auto update = manager.step(frame(stamp, {first, other}));
      ASSERT_TRUE(update.committed());
      const auto view = manager.snapshot(stamp);
      ASSERT_TRUE(view);
      ASSERT_EQ(view->tracks.size(), 2U) << seed << '/' << scan;
      for (const auto & track : view->tracks) {
        const unsigned side = track.filter.x.y() < 0 ? 0 : 1;
        if (scan == 1) {
          identity[side] = track.id;
        }
        EXPECT_EQ(track.id, identity[side]) << seed << '/' << scan;
        if (scan >= 3) {
          EXPECT_EQ(track.lifecycle, Lifecycle::confirmed);
        }
      }
    }
  }

  for (unsigned seed = 0; seed < 10; ++seed) {
    TrackManager manager;
    for (std::uint32_t scan = 1; scan <= 4; ++scan) {
      const double offset = 0.20 - 0.02 * scan + 0.002 * seed;
      ASSERT_TRUE(manager.step(frame(scan * 200 * ms,
        {point(2, -offset), point(1, offset)})).committed());
    }
    auto placed = point(49, 0.0, 0.20);
    placed.quality_flags = possible_merge;
    const auto merge = manager.step(frame(second, {placed}));
    ASSERT_TRUE(merge.committed());
    ASSERT_EQ(merge.candidates.size(), 2U);
    for (const auto & pair : merge.candidates) {
      EXPECT_TRUE(pair.ambiguous);
      EXPECT_FALSE(pair.matched);
    }
    const auto snapshot = manager.snapshot(second);
    ASSERT_EQ(snapshot->tracks.size(), 2U);
    for (const auto & track : snapshot->tracks) {
      EXPECT_EQ(track.lifecycle, Lifecycle::coasting);
      EXPECT_EQ(track.last_observed, 800 * ms);
    }
  }
}

TEST(P203, Occlusion)
{
  for (Nanoseconds gap : {200 * ms, 500 * ms, second, 2 * second}) {
    for (unsigned motion = 0; motion < 3; ++motion) {
      for (unsigned repeat = 0; repeat < 5; ++repeat) {
        SCOPED_TRACE(::testing::Message() << gap << '/' << motion << '/' << repeat);
        TrackManager manager;
        const double speed = 0.13 + repeat * 0.01;
        for (std::uint64_t scan = 1; scan <= 4; ++scan) {
          ASSERT_TRUE(manager.step(frame(scan * 200 * ms,
            {point(1, speed * 0.20 * scan)})).committed());
        }
        const Nanoseconds observed = 800 * ms;
        const auto before = manager.snapshot(observed);
        ASSERT_EQ(before->tracks.size(), 1U);
        ASSERT_EQ(before->tracks[0].lifecycle, Lifecycle::confirmed);
        for (Nanoseconds age = 100 * ms; age <= gap; age += 100 * ms) {
          const auto stamp = observed + age;
          ASSERT_TRUE(manager.step(frame(stamp, {})).committed());
          const auto coasting = manager.snapshot(stamp);
          ASSERT_EQ(coasting->tracks.size(), 1U);
          const auto & track = coasting->tracks[0];
          EXPECT_EQ(track.lifecycle, Lifecycle::coasting);
          EXPECT_EQ(track.id, before->tracks[0].id);
          EXPECT_EQ(track.last_observed, observed);
          EXPECT_EQ(track.observation_age(), age);
          EXPECT_EQ(track.age_eligible(), age < max_usable_age_ns);
        }
        const auto stamp = observed + gap + 100 * ms;
        const double dt = (stamp - observed) / 1e9;
        auto returned = point(72, before->tracks[0].last_observation.position.x());
        if (motion == 0) {
          returned = point(72, returned.centroid.x() + speed * dt);
        } else if (motion == 1) {
          returned.centroid.y() = returned.extent_min.y() = returned.extent_max.y() = speed * dt;
        }
        const auto update = manager.step(frame(stamp, {returned}));
        ASSERT_TRUE(update.committed());
        const auto after = manager.snapshot(stamp);
        ASSERT_EQ(after->tracks.size(), 1U);
        const auto & track = after->tracks[0];
        if (gap < 2 * second) {
          ASSERT_EQ(update.candidates.size(), 1U);
          EXPECT_TRUE(update.candidates[0].matched);
          EXPECT_TRUE(update.candidates[0].physical_gate);
          EXPECT_EQ(track.id, before->tracks[0].id);
        } else {
          EXPECT_NE(track.id, before->tracks[0].id);
        }
        EXPECT_EQ(track.last_observed, stamp);
      }
    }
  }
}

}  // namespace
}  // namespace cmr::tracking
