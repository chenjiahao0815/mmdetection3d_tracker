#include "mmdetection3d_tracker/tracker.hpp"
#include "mmdetection3d_tracker/cloud.hpp"
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <cstring>
#include <gtest/gtest.h>
using namespace mmdetection3d_tracker;

TEST(Tracker, AssociationMotionAndExpiry)
{
  Tracker tracker({});
  Box moving{{0., 0., 1.}, {4., 2., 1.5}, Eigen::Quaterniond::Identity(), .9};
  Box parked = moving;
  parked.center.y() = 4.;
  for (int i = 0; i <= 55; ++i) {
    moving.center.x() = .1 * i;
    auto boxes = i % 2 ? std::vector<Box>{parked, moving} : std::vector<Box>{moving, parked};
    const auto & tracks = tracker.update(boxes, i * .1, false);
    ASSERT_EQ(tracks.size(), 2u);
    if (i == 55) {
      EXPECT_EQ(tracks[0].id, 1);
      EXPECT_EQ(tracks[0].state, State::Dynamic);
      EXPECT_NEAR(tracks[0].kf.velocity().x(), 1., .05);
      EXPECT_EQ(tracks[1].state, State::Static);
    }
  }
  EXPECT_EQ(tracker.update({}, 5.6, false).front().missed, 1);
  EXPECT_EQ(tracker.update({moving}, 5.7, false).front().id, 1);
  EXPECT_TRUE(tracker.update({}, 7., false).empty());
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
  ASSERT_EQ(filtered.size(), 2u);
  EXPECT_FLOAT_EQ(filtered[0][0], 1.f);
  EXPECT_FLOAT_EQ(filtered[1][0], 1.01f);
  EXPECT_FLOAT_EQ(filtered[1][3], 0.f);
}
