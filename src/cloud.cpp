#include "mmdetection3d_tracker/cloud.hpp"
#include <algorithm>
#include <cstring>
#include <stdexcept>

namespace mmdetection3d_tracker
{
namespace
{
using Field = sensor_msgs::msg::PointField;
const Field * field(const sensor_msgs::msg::PointCloud2 & msg, const char * name)
{
  for (const auto & f : msg.fields) {
    if (f.name == name && f.count > 0 && f.offset < msg.point_step) {
      return &f;
    }
  }
  return nullptr;
}

template<class T>
T read(const uint8_t * bytes, bool swap)
{
  T v;
  auto dst = reinterpret_cast<uint8_t *>(&v);
  if (swap) {
    std::reverse_copy(bytes, bytes + sizeof(T), dst);
  } else {
    std::memcpy(dst, bytes, sizeof(T));
  }
  return v;
}
}

FilteredCloud filterCloud(
  const sensor_msgs::msg::PointCloud2 & msg, const Eigen::Isometry3d & map_from_cloud,
  const Eigen::Isometry3d & lidar_from_cloud, const Eigen::Vector2d & robot,
  const DistanceGrid & grid, const FilterParams & p)
{
  FilteredCloud points;
  if (!msg.width || !msg.height) {
    return points;
  }
  if (size_t(msg.width) * msg.point_step > msg.row_step ||
      size_t(msg.height) * msg.row_step > msg.data.size()) {
    throw std::invalid_argument("truncated PointCloud2");
  }
  std::array<unsigned, 3> offsets;
  const char * names[] = {"x", "y", "z"};
  for (int i = 0; i < 3; ++i) {
    const auto * f = field(msg, names[i]);
    if (!f || f->datatype != Field::FLOAT32 || msg.point_step - f->offset < sizeof(float)) {
      throw std::invalid_argument("PointCloud2 requires float32 XYZ");
    }
    offsets[i] = f->offset;
  }
  const auto * intensity = field(msg, "intensity");
  const uint16_t one = 1;
  const bool host_big = *reinterpret_cast<const uint8_t *>(&one) == 0;
  const bool swap = msg.is_bigendian != host_big;
  points.lidar.reserve(size_t(msg.width) * msg.height);
  points.world.reserve(size_t(msg.width) * msg.height);
  for (unsigned row = 0; row < msg.height; ++row) {
    auto ptr = msg.data.data() + size_t(row) * msg.row_step;
    for (unsigned col = 0; col < msg.width; ++col, ptr += msg.point_step) {
      Eigen::Vector3d local(read<float>(ptr + offsets[0], swap), read<float>(ptr + offsets[1], swap),
                            read<float>(ptr + offsets[2], swap));
      if (!local.allFinite()) {
        continue;
      }
      const Eigen::Vector3d world = map_from_cloud * local;
      if (world.z() < p.z_min || world.z() > p.z_max ||
          (world.head<2>() - robot).squaredNorm() > p.radius * p.radius ||
          grid.distance(world.x(), world.y()) < p.map_dist) {
        continue;
      }
      float value = 0;
      if (intensity) {
        const auto * raw = ptr + intensity->offset;
        const auto avail = msg.point_step - intensity->offset;
        if (intensity->datatype == Field::FLOAT32 && avail >= 4) {
          value = read<float>(raw, swap);
        } else if (intensity->datatype == Field::UINT8) {
          value = *raw;
        } else if (intensity->datatype == Field::UINT16 && avail >= 2) {
          value = read<uint16_t>(raw, swap);
        }
      }
      const Eigen::Vector3f xyz = (lidar_from_cloud * local).cast<float>();
      points.world.push_back(world);
      points.lidar.push_back({xyz.x(), xyz.y(), xyz.z(), std::isfinite(value) ? value : 0.f, 0.f});
    }
  }
  return points;
}
}
