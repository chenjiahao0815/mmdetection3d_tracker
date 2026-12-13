#pragma once

#include <Eigen/Core>
#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <vector>

namespace mmdetection3d_tracker::geometry
{

inline double cross2d(const Eigen::Vector2d & o, const Eigen::Vector2d & a, const Eigen::Vector2d & b)
{
  return (a.x() - o.x()) * (b.y() - o.y()) - (a.y() - o.y()) * (b.x() - o.x());
}

inline double polygonArea(const std::vector<Eigen::Vector2d> & poly)
{
  double a = 0.0;
  const int n = static_cast<int>(poly.size());
  for (int i = 0; i < n; ++i) {
    const Eigen::Vector2d & p = poly[static_cast<size_t>(i)];
    const Eigen::Vector2d & q = poly[static_cast<size_t>((i + 1) % n)];
    a += p.x() * q.y() - q.x() * p.y();
  }
  return 0.5 * a;
}

inline void ensureCcw(std::vector<Eigen::Vector2d> & poly)
{
  if (polygonArea(poly) < 0.0) {
    std::reverse(poly.begin(), poly.end());
  }
}

inline std::vector<Eigen::Vector2d> convexHull(std::vector<Eigen::Vector2d> pts)
{
  std::sort(pts.begin(), pts.end(), [](const Eigen::Vector2d & a, const Eigen::Vector2d & b) {
    return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y());
  });
  pts.erase(std::unique(pts.begin(), pts.end(), [](const Eigen::Vector2d & a, const Eigen::Vector2d & b) {
    return (a - b).squaredNorm() < 1e-12;
  }), pts.end());

  std::vector<Eigen::Vector2d> h(pts.size() * 2);
  int k = 0;
  for (size_t i = 0; i < pts.size(); ++i) {
    while (k >= 2 && cross2d(h[static_cast<size_t>(k - 2)], h[static_cast<size_t>(k - 1)], pts[i]) <= 0.0) {
      --k;
    }
    h[static_cast<size_t>(k++)] = pts[i];
  }
  const int t = k + 1;
  for (int i = static_cast<int>(pts.size()) - 2; i >= 0; --i) {
    while (k >= t &&
      cross2d(h[static_cast<size_t>(k - 2)], h[static_cast<size_t>(k - 1)], pts[static_cast<size_t>(i)]) <= 0.0)
    {
      --k;
    }
    h[static_cast<size_t>(k++)] = pts[static_cast<size_t>(i)];
  }
  // 上链会把起点再写一次。只有一个点时没有这条回边，不能减掉它。
  if (k < 2) {
    h.resize(static_cast<size_t>(std::max(k, 0)));
    return h;
  }
  h.resize(static_cast<size_t>(k - 1));
  ensureCcw(h);
  return h;
}

inline bool pointInPolygon(const Eigen::Vector2d & p, const std::vector<Eigen::Vector2d> & poly)
{
  bool inside = false;
  const int n = static_cast<int>(poly.size());
  for (int i = 0, j = n - 1; i < n; j = i++) {
    const double xi = poly[static_cast<size_t>(i)].x();
    const double yi = poly[static_cast<size_t>(i)].y();
    const double xj = poly[static_cast<size_t>(j)].x();
    const double yj = poly[static_cast<size_t>(j)].y();
    const bool intersect = ((yi > p.y()) != (yj > p.y())) &&
      (p.x() < (xj - xi) * (p.y() - yi) / (yj - yi + 1e-18) + xi);
    if (intersect) {
      inside = !inside;
    }
  }
  return inside;
}

inline double distPointSeg(const Eigen::Vector2d & p, const Eigen::Vector2d & a, const Eigen::Vector2d & b)
{
  const Eigen::Vector2d ab = b - a;
  const double denom = ab.squaredNorm();
  if (denom < 1e-18) {
    return (p - a).norm();
  }
  double t = (p - a).dot(ab) / denom;
  t = std::clamp(t, 0.0, 1.0);
  return (a + t * ab - p).norm();
}

inline bool pointInExpandedHull(
  const Eigen::Vector2d & p, const std::vector<Eigen::Vector2d> & hull, double expand)
{
  if (hull.empty()) {
    return false;
  }
  if (hull.size() == 1) {
    return (p - hull.front()).norm() <= expand;
  }
  if (hull.size() == 2) {
    return distPointSeg(p, hull[0], hull[1]) <= expand;
  }
  if (pointInPolygon(p, hull)) {
    return true;
  }
  if (expand <= 0.0) {
    return false;
  }
  const int n = static_cast<int>(hull.size());
  for (int i = 0; i < n; ++i) {
    if (distPointSeg(p, hull[static_cast<size_t>(i)], hull[static_cast<size_t>((i + 1) % n)]) <= expand) {
      return true;
    }
  }
  return false;
}

inline Eigen::Vector2d segmentIntersect(
  const Eigen::Vector2d & s, const Eigen::Vector2d & e,
  const Eigen::Vector2d & a, const Eigen::Vector2d & b)
{
  const Eigen::Vector2d ds = e - s;
  const Eigen::Vector2d db = b - a;
  const double den = ds.x() * db.y() - ds.y() * db.x();
  if (std::abs(den) < 1e-12) {
    return e;
  }
  const double t = ((a.x() - s.x()) * db.y() - (a.y() - s.y()) * db.x()) / den;
  return s + t * ds;
}

inline std::vector<Eigen::Vector2d> clipConvex(
  const std::vector<Eigen::Vector2d> & subject, const std::vector<Eigen::Vector2d> & clip)
{
  std::vector<Eigen::Vector2d> out = subject;
  const int nc = static_cast<int>(clip.size());
  for (int i = 0; i < nc; ++i) {
    if (out.empty()) {
      break;
    }
    const Eigen::Vector2d & a = clip[static_cast<size_t>(i)];
    const Eigen::Vector2d & b = clip[static_cast<size_t>((i + 1) % nc)];
    const std::vector<Eigen::Vector2d> in = out;
    out.clear();
    const int ni = static_cast<int>(in.size());
    for (int j = 0; j < ni; ++j) {
      const Eigen::Vector2d & p = in[static_cast<size_t>(j)];
      const Eigen::Vector2d & q = in[static_cast<size_t>((j + 1) % ni)];
      const bool p_in = cross2d(a, b, p) >= -1e-12;
      const bool q_in = cross2d(a, b, q) >= -1e-12;
      if (p_in && q_in) {
        out.push_back(q);
      } else if (p_in && !q_in) {
        out.push_back(segmentIntersect(p, q, a, b));
      } else if (!p_in && q_in) {
        out.push_back(segmentIntersect(p, q, a, b));
        out.push_back(q);
      }
    }
  }
  return out;
}

inline double convexIou(
  const std::vector<Eigen::Vector2d> & a, const std::vector<Eigen::Vector2d> & b)
{
  const double aa = std::abs(polygonArea(a));
  const double ab = std::abs(polygonArea(b));
  if (aa < 1e-8 || ab < 1e-8) {
    return 0.0;
  }
  const std::vector<Eigen::Vector2d> inter = clipConvex(a, b);
  const double ai = std::abs(polygonArea(inter));
  const double uni = aa + ab - ai;
  if (uni < 1e-8) {
    return 0.0;
  }
  return std::clamp(ai / uni, 0.0, 1.0);
}

inline double pointInHullRatio(
  const std::vector<Eigen::Vector3d> & pts,
  const std::vector<Eigen::Vector2d> & hull,
  double expand)
{
  if (pts.empty() || hull.empty()) {
    return 0.0;
  }
  int inside = 0;
  for (const Eigen::Vector3d & p : pts) {
    if (pointInExpandedHull(Eigen::Vector2d(p.x(), p.y()), hull, expand)) {
      ++inside;
    }
  }
  return static_cast<double>(inside) / static_cast<double>(pts.size());
}

inline double pcaAspectRatio(const std::vector<Eigen::Vector3d> & pts)
{
  if (pts.empty()) {
    return 1.0;
  }
  Eigen::Vector2d mean = Eigen::Vector2d::Zero();
  for (const Eigen::Vector3d & p : pts) {
    mean += Eigen::Vector2d(p.x(), p.y());
  }
  mean /= static_cast<double>(pts.size());
  Eigen::Matrix2d c = Eigen::Matrix2d::Zero();
  for (const Eigen::Vector3d & p : pts) {
    const Eigen::Vector2d d(p.x() - mean.x(), p.y() - mean.y());
    c += d * d.transpose();
  }
  c /= static_cast<double>(pts.size());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(c);
  if (es.info() != Eigen::Success) {
    return 1.0;
  }
  const double l0 = std::max(es.eigenvalues()(0), 1e-9);
  const double l1 = std::max(es.eigenvalues()(1), 1e-9);
  return std::sqrt(std::max(l0, l1) / std::min(l0, l1));
}

}  // namespace mmdetection3d_tracker::geometry
