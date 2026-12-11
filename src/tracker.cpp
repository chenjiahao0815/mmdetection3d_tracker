#include "mmdetection3d_tracker/tracker.hpp"
#include <algorithm>
#include <tuple>

namespace mmdetection3d_tracker
{
Track::Track(int track_id, const Box & detection, double at)
: id(track_id), box(detection), seen(at), updated(at)
{
  kf.init(box.center.x(), box.center.y());
  history.emplace_back(at, kf.position());
}

void Tracker::observe(Track & t, const Box & box, double at, bool freeze)
{
  const double dt = t.missed ? 0. : at - t.seen;
  if (t.missed) {
    t.moving_time = t.settled_time = 0.;
  }
  t.kf.update(box.center.x(), box.center.y(), p_.kalman_r);
  t.box = box;
  t.seen = at;
  t.missed = 0;
  t.history.emplace_back(at, t.kf.position());
  while (t.history.size() > 1 && at - t.history[1].first >= p_.t_win) {
    t.history.pop_front();
  }
  if (at - t.history.front().first < p_.t_win) {
    return;
  }
  const double distance = (t.kf.position() - t.history.front().second).norm();
  const bool moving = !freeze && t.kf.speed() > p_.v_dyn && distance >= p_.d_win_min;
  const bool settled = t.kf.speed() < p_.v_stat && distance < p_.d_win_min;
  t.moving_time = moving ? t.moving_time + dt : 0.;
  t.settled_time = settled ? t.settled_time + dt : 0.;
  if (moving && t.moving_time >= p_.t_dyn) {
    t.state = State::Dynamic;
  } else if (settled && t.settled_time >= p_.t_settle) {
    t.state = State::Static;
  }
}

const std::vector<Track> & Tracker::update(const std::vector<Box> & boxes, double at, bool freeze)
{
  tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(), [&](const Track & t) {
    return at < t.updated || at - t.seen > p_.max_track_gap;
  }), tracks_.end());
  std::vector<std::tuple<double, size_t, size_t>> candidates;
  for (size_t i = 0; i < tracks_.size(); ++i) {
    Track & t = tracks_[i];
    t.kf.predict(at - t.updated, p_.kalman_q);
    t.updated = at;
    const double gate = p_.d_max + p_.v_cap * (at - t.seen);
    for (size_t j = 0; j < boxes.size(); ++j) {
      const double d = (t.kf.position() - boxes[j].center.head<2>()).norm();
      if (d <= gate) {
        const double shape = (boxes[j].size.array() / t.box.size.array()).log().matrix().norm();
        candidates.emplace_back(d / gate + shape, i, j);
      }
    }
  }
  std::sort(candidates.begin(), candidates.end());
  std::vector<bool> matched(tracks_.size()), used(boxes.size());
  for (const auto & [cost, i, j] : candidates) {
    if (!matched[i] && !used[j]) {
      observe(tracks_[i], boxes[j], at, freeze);
      matched[i] = used[j] = true;
    }
  }
  for (size_t i = 0; i < tracks_.size(); ++i) {
    if (!matched[i]) {
      ++tracks_[i].missed;
    }
  }
  tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(), [&](const Track & t) {
    return t.missed > p_.coast_frames;
  }), tracks_.end());
  for (size_t j = 0; j < boxes.size(); ++j) {
    if (!used[j]) {
      tracks_.emplace_back(next_id_++, boxes[j], at);
    }
  }
  return tracks_;
}
}
