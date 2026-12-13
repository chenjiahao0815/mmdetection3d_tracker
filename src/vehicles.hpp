#pragma once

#include "mmdetection3d_tracker/msg/vehicle_array.hpp"
#include "mmdetection3d_tracker/tracker.hpp"
#include <tf2_eigen/tf2_eigen.hpp>

namespace mmdetection3d_tracker
{
inline msg::VehicleArray makeVehicles(
  const std_msgs::msg::Header & header, const std::vector<Track> & tracks)
{
  msg::VehicleArray result;
  result.header = header;
  result.vehicles.reserve(tracks.size());
  for (const auto & t : tracks) {
    auto & v = result.vehicles.emplace_back();
    v.id = t.id;
    v.state = static_cast<uint8_t>(t.state);
    v.pose.position.x = t.box.center.x();
    v.pose.position.y = t.box.center.y();
    v.pose.position.z = t.box.center.z();
    v.pose.orientation = tf2::toMsg(t.box.orientation);
    v.size.x = t.box.size.x();
    v.size.y = t.box.size.y();
    v.size.z = t.box.size.z();
    v.velocity.x = t.velocity.x();
    v.velocity.y = t.velocity.y();
    v.score = t.box.score;
    v.detection_age = t.detection_age;
  }
  return result;
}
}  // namespace mmdetection3d_tracker
