#pragma once
#include "mmdetection3d_tracker/tracker.hpp"
#include <visualization_msgs/msg/marker_array.hpp>
#include <set>

namespace mmdetection3d_tracker
{
visualization_msgs::msg::MarkerArray makeMarkers(const std_msgs::msg::Header & header,
  const std::vector<Track> & tracks, double lifetime, std::set<int> & previous);
}
