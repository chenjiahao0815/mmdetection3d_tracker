#pragma once
#include "mmdetection3d_tracker/kalman.hpp"
#include <Eigen/Geometry>
#include <deque>
#include <vector>

namespace mmdetection3d_tracker
{
struct Box
{
  Eigen::Vector3d center, size;
  Eigen::Quaterniond orientation;
  double score;
};
struct TrackingParams
{
  double kalman_q = 1., kalman_r = .05, d_max = 1.35, v_cap = 10., max_track_gap = .8;
  double t_win = .5, d_win_min = .12, v_dyn = .3, v_stat = .25, t_dyn = .4, t_settle = 2.;
  int coast_frames = 3;
};
enum class State {Pending, Dynamic, Static};
struct Track
{
  int id;
  Box box;
  ConstantVelocityKalman kf;
  State state = State::Pending;
  double seen, updated, moving_time = 0, settled_time = 0;
  int missed = 0;
  std::deque<std::pair<double, Eigen::Vector2d>> history;
  Track(int id, const Box & box, double at);
};

class Tracker
{
public:
  explicit Tracker(TrackingParams p) : p_(p) {}
  const std::vector<Track> & update(const std::vector<Box> & boxes, double at, bool freeze);
  void clear() { tracks_.clear(); }
private:
  void observe(Track & track, const Box & box, double at, bool freeze);
  TrackingParams p_;
  int next_id_ = 1;
  std::vector<Track> tracks_;
};
}
