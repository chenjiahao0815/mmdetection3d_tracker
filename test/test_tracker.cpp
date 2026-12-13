#include "mmdetection3d_tracker/tracker.hpp"
#include "mmdetection3d_tracker/cloud.hpp"
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <cstring>
#include <gtest/gtest.h>

using namespace mmdetection3d_tracker;

namespace
{
Box car(double x, double y = 0.)
{
  return {{x, y, .9}, {4., 1.8, 1.6}, Eigen::Quaterniond::Identity(), .9};
}

std::vector<Eigen::Vector3d> outline(double x, double y = 0., int half_length = 20, int half_width = 9)
{
  std::vector<Eigen::Vector3d> points;
  for (int a = -half_length; a <= half_length; ++a) {
    for (int b = -half_width; b <= half_width; ++b) {
      if (std::abs(a) == half_length || std::abs(b) == half_width) {
        points.emplace_back(x + .1 * a, y + .1 * b, .9);
      }
    }
  }
  return points;
}

std::vector<Track> frame(
  Tracker & tracker, int i, const std::vector<Box> & boxes,
  const std::vector<Eigen::Vector3d> & points, bool freeze = false)
{
  return tracker.update(boxes, points, DistanceGrid{}, .5, Eigen::Vector2d::Zero(),
    rclcpp::Time(1000000000LL + i * 100000000LL, RCL_ROS_TIME), freeze);
}
}  // namespace

TEST(Tracker, MovingCarAndParkedCar)
{
  Tracker tracker({});
  for (int i = 0; i <= 50; ++i) {
    auto points = outline(.1 * i);
    auto parked = outline(0., 4.);
    points.insert(points.end(), parked.begin(), parked.end());
    std::vector<Box> boxes{car(.1 * i), car(0., 4.)};
    if (i % 2) {
      std::swap(boxes[0], boxes[1]);
    }
    const auto tracks = frame(tracker, i, boxes, points);
    if (i == 0) {
      EXPECT_TRUE(tracks.empty());
    } else if (i == 50) {
      ASSERT_EQ(tracks.size(), 2u);
      for (const auto & t : tracks) {
        if (t.box.center.y() == 0.) {
          EXPECT_EQ(t.state, State::Dynamic);
          EXPECT_NEAR(t.velocity.x(), 1., .05);
        } else {
          EXPECT_EQ(t.state, State::Static);
          EXPECT_TRUE(t.velocity.isZero());
        }
      }
    }
  }
}

TEST(Tracker, ShortDropoutUsesOnlyRealPointsAndExpires)
{
  Tracker tracker({});
  int id = 0;
  for (int i = 0; i <= 30; ++i) {
    auto tracks = frame(tracker, i, {car(.1 * i)}, outline(.1 * i));
    if (i == 30) {
      ASSERT_EQ(tracks.size(), 1u);
      id = tracks[0].id;
      ASSERT_EQ(tracks[0].state, State::Dynamic);
    }
  }
  for (int i = 31; i <= 46; ++i) {
    auto tracks = frame(tracker, i, {}, outline(.1 * i));
    if (i == 35) {
      ASSERT_EQ(tracks.size(), 1u);
      EXPECT_EQ(tracks[0].state, State::Dynamic);
      EXPECT_EQ(tracks[0].id, id);
      EXPECT_NEAR(tracks[0].box.center.x(), 3.5, .05);
      EXPECT_NEAR(tracks[0].detection_age, .5, 1e-6);
    }
    if (i >= 45) {
      EXPECT_TRUE(tracks.empty());
    }
  }
}

TEST(Tracker, NoPointOrSingleFalseBoxCannotConfirmCar)
{
  Tracker tracker({});
  for (int i = 0; i < 40; ++i) {
    std::vector<Box> boxes;
    if (i == 18) {
      boxes.push_back(car(.1 * i));
    }
    EXPECT_TRUE(frame(tracker, i, boxes, outline(.1 * i, 0., 8, 4)).empty());
  }
  EXPECT_TRUE(frame(tracker, 40, {car(4.)}, outline(4.)).empty());
  ASSERT_EQ(frame(tracker, 41, {car(4.1)}, outline(4.1)).size(), 1u);
  EXPECT_TRUE(frame(tracker, 42, {car(4.2)}, {}).empty());
  EXPECT_TRUE(frame(tracker, 43, {car(4.3)}, outline(4.3)).empty());
}

TEST(Tracker, OneBoxCannotLabelTwoClustersAndRejectsSideTarget)
{
  Tracker tracker({});
  auto points = outline(.35, .7, 7, 1);
  auto body = outline(0., -.65, 19, 1);
  points.insert(points.end(), body.begin(), body.end());
  frame(tracker, 0, {car(0.)}, points);
  auto result = frame(tracker, 1, {car(0.)}, points);
  ASSERT_EQ(result.size(), 1u);
  EXPECT_LT(result.front().observation.y(), 0.);
  tracker.clear();
  for (int i = 0; i < 10; ++i) {
    EXPECT_TRUE(frame(tracker, i, {car(0.)}, outline(0., 1.9, 8, 2)).empty());
  }
}

TEST(Tracker, MovingVisibleFaceWithFixedBoxIsNotMovingCar)
{
  Tracker tracker({});
  for (int i = 0; i <= 30; ++i) {
    auto tracks = frame(tracker, i, {car(i == 16 ? 1. : 0.)}, outline(-1.5 + .1 * i, 0., 8, 4));
    for (const auto & t : tracks) {
      EXPECT_NE(t.state, State::Dynamic);
      EXPECT_TRUE(t.velocity.isZero());
    }
  }
}

TEST(Tracker, TimeJumpResetFreezeAndObservedRadius)
{
  TrackingParams params;
  params.vehicle_radius = 8.;
  Tracker tracker(params);
  frame(tracker, 0, {car(8.5)}, outline(8.5));
  EXPECT_TRUE(frame(tracker, 1, {car(8.3)}, outline(8.3)).empty());
  ASSERT_EQ(frame(tracker, 2, {car(8.1)}, outline(7.9)).size(), 1u);
  EXPECT_TRUE(frame(tracker, 2, {car(8.1)}, outline(7.9)).empty());
  EXPECT_TRUE(frame(tracker, 1, {car(7.9)}, outline(7.9)).empty());
  EXPECT_TRUE(frame(tracker, 10, {car(7.9)}, outline(7.9)).empty());
  for (int i = 11; i < 40; ++i) {
    const double x = 7.9 - .1 * (i - 10);
    auto tracks = frame(tracker, i, {car(x)}, outline(x), true);
    ASSERT_EQ(tracks.size(), 1u);
    EXPECT_EQ(tracks.front().state, State::Pending);
    EXPECT_TRUE(tracks.front().velocity.isZero());
  }
}

TEST(Tracker, RejectsInvalidParameters)
{
  TrackingParams params;
  params.min_car_hits = 0;
  EXPECT_THROW(Tracker{params}, std::invalid_argument);
  params.min_car_hits = 2;
  params.min_box_coverage = 1.5;
  EXPECT_THROW(Tracker{params}, std::invalid_argument);
}

TEST(Preprocess, MapHeightRobotRadiusAndOriginalPointDensity)
{
  nav_msgs::msg::OccupancyGrid map;
  map.info.width = map.info.height = 20;
  map.info.resolution = .5;
  map.info.origin.orientation.w = 1.;
  map.data.assign(400, -1);
  map.data[4 * 20 + 4] = 100;
  DistanceGrid grid;
  grid.update(map, 50);
  EXPECT_DOUBLE_EQ(grid.distance(2.6, 2.6), 1.0);

  sensor_msgs::msg::PointCloud2 cloud;
  cloud.height = 1;
  sensor_msgs::PointCloud2Modifier mod(cloud);
  mod.setPointCloud2FieldsByString(1, "xyz");
  std::vector<std::array<float, 3>> points{
    {0, 0, 0}, {.5, 0, 0}, {1, 0, 0}, {1.01f, 0, 0}, {1, 0, 2}, {20, 0, 0}};
  mod.resize(points.size());
  for (size_t i = 0; i < points.size(); ++i) {
    std::memcpy(cloud.data.data() + i * cloud.point_step, points[i].data(), 3 * sizeof(float));
  }
  Eigen::Isometry3d world = Eigen::Isometry3d::Identity();
  world.translation() = Eigen::Vector3d(2., 2., .5);
  auto filtered = filterCloud(cloud, world, Eigen::Isometry3d::Identity(), {2., 2.},
                              grid, {-.5, 1.8, 5., .51});
  ASSERT_EQ(filtered.lidar.size(), 2u);
  ASSERT_EQ(filtered.world.size(), filtered.lidar.size());
  EXPECT_NEAR(filtered.world[0].x(), 3., 1e-6);
  EXPECT_FLOAT_EQ(filtered.lidar[0][0], 1.f);
  EXPECT_FLOAT_EQ(filtered.lidar[1][0], 1.01f);
  EXPECT_FLOAT_EQ(filtered.lidar[1][3], 0.f);
}

TEST(Tracker, SlowCarStartsAndStops)
{
  Tracker tracker({});
  for (int i = 0; i <= 85; ++i) {
    const double x = .05 * std::min(i, 45);
    auto tracks = frame(tracker, i, {car(x)}, outline(x));
    if (i == 35) {
      ASSERT_EQ(tracks.size(), 1u);
      EXPECT_EQ(tracks.front().state, State::Dynamic);
      EXPECT_NEAR(tracks.front().velocity.x(), .5, .08);
    }
    if (i == 85) {
      ASSERT_EQ(tracks.size(), 1u);
      EXPECT_EQ(tracks.front().state, State::Static);
      EXPECT_TRUE(tracks.front().velocity.isZero());
    }
  }
}

TEST(Tracker, OppositeBoxDirectionCannotConfirmMotion)
{
  Tracker tracker({});
  for (int i = 0; i <= 15; ++i) {
    auto tracks = frame(tracker, i, {car(.8 - .1 * i)}, outline(-.8 + .1 * i, 0., 8, 4));
    for (const auto & t : tracks) {
      EXPECT_NE(t.state, State::Dynamic);
    }
  }
}
