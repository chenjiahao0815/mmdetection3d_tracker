#include "mmdetection3d_tracker/markers.hpp"
#include <rclcpp/duration.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <iomanip>
#include <sstream>

namespace mmdetection3d_tracker
{
visualization_msgs::msg::MarkerArray makeMarkers(const std_msgs::msg::Header & header,
  const std::vector<Track> & tracks, double lifetime, std::set<int> & previous)
{
  using Marker = visualization_msgs::msg::Marker;
  visualization_msgs::msg::MarkerArray out;
  std::set<int> visible;
  for (const auto & t : tracks) {
    visible.insert(t.id);
    Marker box;
    box.ns = "car_box";
    box.id = t.id;
    box.type = Marker::CUBE;
    box.header = header;
    box.lifetime = rclcpp::Duration::from_seconds(lifetime);
    box.pose.orientation = tf2::toMsg(t.box.orientation);
    box.pose.position.x = t.box.center.x();
    box.pose.position.y = t.box.center.y();
    box.pose.position.z = t.box.center.z();
    box.scale.x = t.box.size.x();
    box.scale.y = t.box.size.y();
    box.scale.z = t.box.size.z();
    box.color.r = t.state == State::Static ? .2f : 1.f;
    box.color.g = t.state == State::Dynamic ? .25f : .75f;
    box.color.b = t.state == State::Static ? 1.f : .15f;
    box.color.a = .35f;
    out.markers.push_back(box);

    auto text = box;
    text.ns = "car_speed";
    text.type = Marker::TEXT_VIEW_FACING;
    text.pose.orientation = geometry_msgs::msg::Quaternion();
    text.pose.orientation.w = 1.;
    text.pose.position.z += .4 + .5 * box.scale.z;
    text.scale.z = .35;
    text.color.a = 1.f;
    const char * state = t.state == State::Dynamic ? "moving" :
      t.state == State::Static ? "static" : "pending";
    std::ostringstream label;
    label << "car #" << t.id << " " << state << " " << std::fixed << std::setprecision(2)
          << t.velocity.norm() << " m/s";
    if (t.detection_age > 0.) {
      label << "  held " << std::setprecision(1) << t.detection_age << " s";
    }
    text.text = label.str();
    out.markers.push_back(text);

    Marker arrow = box;
    arrow.ns = "car_velocity";
    arrow.type = Marker::ARROW;
    arrow.pose.orientation = text.pose.orientation;
    arrow.color.a = 1.f;
    arrow.scale.x = .10;
    arrow.scale.y = .22;
    arrow.scale.z = .24;
    if (t.state == State::Dynamic && t.velocity.norm() > 1e-4) {
      arrow.points.resize(2);
      arrow.points.back().x = t.velocity.x();
      arrow.points.back().y = t.velocity.y();
    } else {
      arrow.action = Marker::DELETE;
    }
    out.markers.push_back(arrow);
  }
  for (int id : previous) {
    if (!visible.count(id)) {
      for (const char * ns : {"car_box", "car_speed", "car_velocity"}) {
        Marker del;
        del.header = header;
        del.ns = ns;
        del.id = id;
        del.action = Marker::DELETE;
        out.markers.push_back(del);
      }
    }
  }
  previous = std::move(visible);
  return out;
}
}
