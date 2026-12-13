#pragma once
#include "mmdetection3d_tracker/centerpoint.hpp"
#include "mmdetection3d_tracker/distance_grid.hpp"
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace mmdetection3d_tracker
{
struct FilterParams
{
  double z_min, z_max, radius, map_dist;
};
// 两路来自相同筛选结果，保留 map 双精度坐标，不用网络的 float 坐标反算。
struct FilteredCloud
{
  std::vector<LidarPoint> lidar;
  std::vector<Eigen::Vector3d> world;
};
FilteredCloud filterCloud(
  const sensor_msgs::msg::PointCloud2 & msg, const Eigen::Isometry3d & map_from_cloud,
  const Eigen::Isometry3d & lidar_from_cloud, const Eigen::Vector2d & robot,
  const DistanceGrid & grid, const FilterParams & params);
}
