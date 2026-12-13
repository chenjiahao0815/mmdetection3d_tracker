#include "geometry_tracker.hpp"
#include "geometry.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace mmdetection3d_tracker::geometry
{
namespace
{

struct CellKey
{
  int x{0};
  int y{0};
  bool operator==(const CellKey & o) const { return x == o.x && y == o.y; }
};

struct CellHash
{
  std::size_t operator()(const CellKey & k) const
  {
    return (static_cast<std::size_t>(static_cast<uint32_t>(k.x)) << 32) ^
           static_cast<std::size_t>(static_cast<uint32_t>(k.y));
  }
};

struct VoxelKey
{
  int x{0};
  int y{0};
  int z{0};
  bool operator==(const VoxelKey & o) const { return x == o.x && y == o.y && z == o.z; }
};

struct VoxelHash
{
  std::size_t operator()(const VoxelKey & k) const
  {
    std::size_t h = static_cast<std::size_t>(static_cast<uint32_t>(k.x));
    h ^= static_cast<std::size_t>(static_cast<uint32_t>(k.y)) + 0x9e3779b9 + (h << 6) + (h >> 2);
    h ^= static_cast<std::size_t>(static_cast<uint32_t>(k.z)) + 0x9e3779b9 + (h << 6) + (h >> 2);
    return h;
  }
};

struct VoxelAcc
{
  Eigen::Vector3d sum{Eigen::Vector3d::Zero()};
  int n{0};
};

}  // namespace

std::vector<Eigen::Vector3d> voxelDownsample(
  const std::vector<Eigen::Vector3d> & points, double leaf)
{
  if (leaf <= 1e-6) {
    return points;
  }

  const double inv = 1.0 / leaf;
  std::unordered_map<VoxelKey, VoxelAcc, VoxelHash> grid;
  grid.reserve(points.size());
  for (const Eigen::Vector3d & p : points) {
    VoxelKey key;
    key.x = static_cast<int>(std::floor(p.x() * inv));
    key.y = static_cast<int>(std::floor(p.y() * inv));
    key.z = static_cast<int>(std::floor(p.z() * inv));
    VoxelAcc & acc = grid[key];
    acc.sum += p;
    ++acc.n;
  }

  std::vector<Eigen::Vector3d> out;
  out.reserve(grid.size());
  for (const auto & kv : grid) {
    out.push_back(kv.second.sum / static_cast<double>(kv.second.n));
  }
  return out;
}

std::vector<Cluster> clusterResidualPoints(
  const std::vector<Eigen::Vector3d> & residual_points, const Params & params)
{
  std::vector<Cluster> clusters;
  if (residual_points.empty() || params.cluster_tolerance <= 1e-6) {
    return clusters;
  }

  const double cell = params.cluster_tolerance;
  std::unordered_map<CellKey, std::vector<int>, CellHash> grid;
  grid.reserve(residual_points.size());
  for (int i = 0; i < static_cast<int>(residual_points.size()); ++i) {
    const Eigen::Vector3d & p = residual_points[static_cast<size_t>(i)];
    CellKey key;
    key.x = static_cast<int>(std::floor(p.x() / cell));
    key.y = static_cast<int>(std::floor(p.y() / cell));
    grid[key].push_back(i);
  }

  std::unordered_set<int> visited;
  visited.reserve(residual_points.size());

  for (int seed = 0; seed < static_cast<int>(residual_points.size()); ++seed) {
    if (visited.count(seed) != 0) {
      continue;
    }
    std::vector<int> stack{seed};
    std::vector<int> members;
    while (!stack.empty()) {
      const int idx = stack.back();
      stack.pop_back();
      if (!visited.insert(idx).second) {
        continue;
      }
      members.push_back(idx);
      const Eigen::Vector3d & p = residual_points[static_cast<size_t>(idx)];
      const int cx = static_cast<int>(std::floor(p.x() / cell));
      const int cy = static_cast<int>(std::floor(p.y() / cell));
      for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
          CellKey nb{cx + dx, cy + dy};
          auto it = grid.find(nb);
          if (it == grid.end()) {
            continue;
          }
          for (int j : it->second) {
            if (visited.count(j) != 0) {
              continue;
            }
            const Eigen::Vector3d & q = residual_points[static_cast<size_t>(j)];
            const double dxy = (Eigen::Vector2d(p.x(), p.y()) - Eigen::Vector2d(q.x(), q.y())).norm();
            if (dxy <= params.cluster_tolerance) {
              stack.push_back(j);
            }
          }
        }
      }
    }

    if (static_cast<int>(members.size()) < params.min_cluster_points) {
      continue;
    }

    Cluster c;
    c.points.reserve(members.size());
    c.centroid.setZero();
    std::vector<Eigen::Vector2d> xy;
    xy.reserve(members.size());
    for (int idx : members) {
      const Eigen::Vector3d & p = residual_points[static_cast<size_t>(idx)];
      c.points.push_back(p);
      c.centroid += Eigen::Vector2d(p.x(), p.y());
      xy.emplace_back(p.x(), p.y());
    }
    c.n_points = static_cast<int>(c.points.size());
    c.centroid /= static_cast<double>(c.n_points);
    c.hull = convexHull(std::move(xy));
    const double poly_area = std::abs(polygonArea(c.hull));
    double r_max = 0.0;
    for (const Eigen::Vector3d & p : c.points) {
      r_max = std::max(r_max, (Eigen::Vector2d(p.x(), p.y()) - c.centroid).norm());
    }
    const double length = 2.0 * r_max;
    // A single lidar face is a thin strip in xy; shoelace area can be ~0.
    // Keep it if the strip is long enough, and use length*min_face_width for tracking.
    const double face_area = length * std::max(params.min_face_width, 0.0);
    c.area = std::max(poly_area, face_area);
    if (poly_area < params.min_cluster_area && length < params.min_cluster_length) {
      continue;
    }
    clusters.push_back(std::move(c));
  }

  std::sort(clusters.begin(), clusters.end(), [](const Cluster & a, const Cluster & b) {
    return a.n_points > b.n_points;
  });
  if (static_cast<int>(clusters.size()) > params.max_clusters) {
    clusters.resize(static_cast<size_t>(params.max_clusters));
  }
  return clusters;
}

}  // namespace mmdetection3d_tracker::geometry
