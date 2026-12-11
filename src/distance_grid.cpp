#include "mmdetection3d_tracker/distance_grid.hpp"

#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <cmath>
#include <queue>

namespace mmdetection3d_tracker
{

void DistanceGrid::update(const nav_msgs::msg::OccupancyGrid & grid, int occupied_threshold)
{
  source_ = grid;
  width_ = static_cast<int>(grid.info.width);
  height_ = static_cast<int>(grid.info.height);
  resolution_ = grid.info.resolution > 1e-6 ? grid.info.resolution : 0.05;
  origin_x_ = grid.info.origin.position.x;
  origin_y_ = grid.info.origin.position.y;
  const double yaw = tf2::getYaw(grid.info.origin.orientation);
  cos_yaw_ = std::cos(yaw);
  sin_yaw_ = std::sin(yaw);

  const int n = width_ * height_;
  if (n <= 0) {
    valid_ = false;
    dist_m_.clear();
    return;
  }

  std::vector<int> dist_cells(static_cast<size_t>(n), -1);
  std::queue<int> q;
  for (int i = 0; i < n; ++i) {
    if (grid.data[static_cast<size_t>(i)] >= occupied_threshold) {
      dist_cells[static_cast<size_t>(i)] = 0;
      q.push(i);
    }
  }

  const int dx[4] = {1, -1, 0, 0};
  const int dy[4] = {0, 0, 1, -1};
  while (!q.empty()) {
    const int idx = q.front();
    q.pop();
    const int x = idx % width_;
    const int y = idx / width_;
    const int d = dist_cells[static_cast<size_t>(idx)];
    for (int k = 0; k < 4; ++k) {
      const int nx = x + dx[k];
      const int ny = y + dy[k];
      if (nx < 0 || ny < 0 || nx >= width_ || ny >= height_) {
        continue;
      }
      const int nidx = ny * width_ + nx;
      if (dist_cells[static_cast<size_t>(nidx)] >= 0) {
        continue;
      }
      dist_cells[static_cast<size_t>(nidx)] = d + 1;
      q.push(nidx);
    }
  }

  dist_m_.resize(static_cast<size_t>(n));
  for (int i = 0; i < n; ++i) {
    if (dist_cells[static_cast<size_t>(i)] < 0) {
      dist_m_[static_cast<size_t>(i)] = std::numeric_limits<float>::infinity();
    } else {
      dist_m_[static_cast<size_t>(i)] = static_cast<float>(dist_cells[static_cast<size_t>(i)]) *
        static_cast<float>(resolution_);
    }
  }
  valid_ = true;
}

bool DistanceGrid::worldToMap(double x, double y, int & mx, int & my) const
{
  const double dx = x - origin_x_;
  const double dy = y - origin_y_;
  const double lx = dx * cos_yaw_ + dy * sin_yaw_;
  const double ly = -dx * sin_yaw_ + dy * cos_yaw_;
  mx = static_cast<int>(std::floor(lx / resolution_));
  my = static_cast<int>(std::floor(ly / resolution_));
  return mx >= 0 && my >= 0 && mx < width_ && my < height_;
}

double DistanceGrid::distance(double x, double y) const
{
  if (!valid_) {
    return std::numeric_limits<double>::infinity();
  }
  int mx = 0;
  int my = 0;
  if (!worldToMap(x, y, mx, my)) {
    return std::numeric_limits<double>::infinity();
  }
  return static_cast<double>(dist_m_[static_cast<size_t>(my * width_ + mx)]);
}

}  // namespace mmdetection3d_tracker
