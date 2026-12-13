#include "mmdetection3d_tracker/tracker.hpp"
#include "mmdetection3d_tracker/distance_grid.hpp"
#include "car_evidence.hpp"
#include "geometry/geometry.hpp"
#include <algorithm>
#include <optional>
#include <stdexcept>

namespace mmdetection3d_tracker
{
struct Tracker::Impl
{
  explicit Impl(const TrackingParams & p) : params(p), motion(p), cars(p) {}
  TrackingParams params;
  geometry::Tracker motion;
  CarEvidence cars;
  std::optional<rclcpp::Time> last;
};

Tracker::Tracker(const TrackingParams & p) : impl_(std::make_unique<Impl>(p))
{
  if (!(p.kalman_q >= 0 && p.kalman_r > 0 && p.d_max > 0 && p.v_cap >= 0 &&
    p.coast_frames >= 0 && p.max_track_gap > 0 && p.rigid_span > 0 && p.d_win_min >= 0 &&
    p.v_dyn > p.v_stat && p.v_stat >= 0 && p.t_dyn >= 0 && p.t_settle >= 0 &&
    p.voxel_leaf > 0 && p.cluster_tolerance > 0 && p.min_cluster_points > 0 &&
    p.min_dynamic_extent > 0 && p.vehicle_max_extent >= p.min_dynamic_extent &&
    p.vehicle_min_travel > 0 && p.vehicle_motion_timeout > 0))
  {
    throw std::invalid_argument("Invalid geometric tracking parameters");
  }
}
Tracker::~Tracker() = default;

void Tracker::clear()
{
  impl_->motion.clear();
  impl_->cars.clear();
  impl_->last.reset();
}

std::vector<Track> Tracker::update(
  const std::vector<Box> & boxes, const std::vector<Eigen::Vector3d> & points,
  const DistanceGrid & grid, double map_distance, const Eigen::Vector2d & robot,
  const rclcpp::Time & stamp, bool freeze)
{
  const auto & p = impl_->params;
  if (impl_->last) {
    const double dt = (stamp - *impl_->last).seconds();
    if (dt == 0.) {
      return {};
    }
    if (dt < 0. || dt > p.max_track_gap) {
      clear();
    }
  }
  impl_->last = stamp;

  auto clusters = geometry::clusterResidualPoints(geometry::voxelDownsample(points, p.voxel_leaf), p);
  if (grid.valid()) {
    // 与地图接近且细长的整簇通常是残留墙面。
    auto wall = [&](const geometry::Cluster & cluster) {
      double sum = 0.;
      size_t count = 0;
      for (const auto & point : cluster.points) {
        const double d = grid.distance(point.x(), point.y());
        if (std::isfinite(d)) {
          sum += d;
          ++count;
        }
      }
      return count && sum / count < map_distance + p.wall_skin_extra &&
             geometry::pcaAspectRatio(cluster.points) > p.wall_aspect_ratio;
    };
    clusters.erase(std::remove_if(clusters.begin(), clusters.end(), wall), clusters.end());
  }
  // 保留背景点簇作为定位漂移的参照，只有通过车框确认的轨迹才能进入车辆输出。
  impl_->motion.update(clusters, stamp, freeze);
  return impl_->cars.select(impl_->motion.tracks(), boxes, robot, stamp);
}
}  // namespace mmdetection3d_tracker
