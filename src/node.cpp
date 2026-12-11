#include "mmdetection3d_tracker/cloud.hpp"
#include "mmdetection3d_tracker/markers.hpp"
#include <rclcpp/rclcpp.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <cstdlib>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <optional>

namespace mmdetection3d_tracker
{
class TrackerNode : public rclcpp::Node
{
public:
  TrackerNode() : Node("mmdetection3d_tracker"), buffer_(get_clock()), listener_(buffer_)
  {
    map_frame_ = declare_parameter("map_frame", "map");
    base_frame_ = declare_parameter("base_frame", "base_footprint");
    lidar_frame_ = declare_parameter("lidar_frame", "");
    require_map_ = declare_parameter("require_map", true);
    threshold_ = declare_parameter("occupied_threshold", 50);
    filter_.radius = declare_parameter("roi_radius", 50.);
    filter_.map_dist = declare_parameter("map_assoc_dist", .50);
    filter_.z_min = declare_parameter("z_min", -.50);
    filter_.z_max = declare_parameter("z_max", 1.80);
    hz_ = declare_parameter("process_hz", 10.);
    lag_ = declare_parameter("max_cloud_lag", 1.);
    timeout_ = declare_parameter("tf_timeout", .05);
    pose_jump_ = declare_parameter("pose_jump_min", .18);
    freeze_duration_ = declare_parameter("freeze_duration", .70);
    lifetime_ = declare_parameter("marker_lifetime", .5);

    TrackingParams p;
    p.kalman_q = declare_parameter("kalman_q", p.kalman_q);
    p.kalman_r = declare_parameter("kalman_r", p.kalman_r);
    p.d_max = declare_parameter("d_max", p.d_max);
    p.v_cap = declare_parameter("v_cap", p.v_cap);
    p.coast_frames = declare_parameter("coast_frames", p.coast_frames);
    p.max_track_gap = declare_parameter("max_track_gap", p.max_track_gap);
    p.t_win = declare_parameter("t_win", p.t_win);
    p.d_win_min = declare_parameter("d_win_min", p.d_win_min);
    p.v_dyn = declare_parameter("v_dyn", p.v_dyn);
    p.v_stat = declare_parameter("v_stat", p.v_stat);
    p.t_dyn = declare_parameter("t_dyn", p.t_dyn);
    p.t_settle = declare_parameter("t_settle", p.t_settle);
    v_cap_ = p.v_cap;
    const auto score = declare_parameter("score_threshold", .30);
    if (!(p.kalman_q >= 0 && p.kalman_r > 0 && p.d_max > 0 && p.v_cap >= 0 &&
          p.coast_frames >= 0 && p.max_track_gap > 0 && p.t_win > 0 && p.d_win_min >= 0 &&
          p.v_dyn > p.v_stat && p.v_stat >= 0 && p.t_dyn >= 0 && p.t_settle >= 0 &&
          filter_.radius > 0 && filter_.map_dist >= 0 && filter_.z_min <= filter_.z_max &&
          score > 0 && score < 1 && timeout_ >= 0 && lifetime_ > 0)) {
      throw std::invalid_argument("Invalid filter, tracking, or score parameter");
    }
    tracker_ = std::make_unique<Tracker>(p);
    auto path = declare_parameter<std::string>("model_path", "");
    if (path.empty()) {
      path = ament_index_cpp::get_package_share_directory("mmdetection3d_tracker") +
        "/models/centerpoint_pillar02_nus.onnx";
    }
    if (path.rfind("~/", 0) == 0 && std::getenv("HOME")) {
      path = std::string(std::getenv("HOME")) + path.substr(1);
    }
    detector_ = std::make_unique<CenterPoint>(path, declare_parameter("use_cuda", true), score);
    auto map_topic = declare_parameter("map_topic", "/map");
    auto cloud_topic = declare_parameter("cloud_topic", "/ground_map_filter/non_ground");
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      map_topic, rclcpp::QoS(1).transient_local().reliable(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
        const auto & info = msg->info;
        const size_t n = size_t(info.width) * info.height;
        if (msg->header.frame_id != map_frame_ || !n || n != msg->data.size() ||
            n > static_cast<size_t>(std::numeric_limits<int>::max()) || !(info.resolution > 0)) {
          RCLCPP_WARN(get_logger(), "Ignoring invalid occupancy grid or unexpected map frame");
          return;
        }
        grid_.update(*msg, threshold_);
      });
    markers_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      declare_parameter("marker_topic", "/mmdetection3d_tracker/markers"), 1);
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      cloud_topic, rclcpp::SensorDataQoS().keep_last(1),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {onCloud(*msg);});
    RCLCPP_INFO(get_logger(), "CenterPoint ready: %s (%s)", cloud_topic.c_str(), path.c_str());
  }

private:
  Eigen::Isometry3d lookup(const std::string & source, const rclcpp::Time & stamp)
  {
    return tf2::transformToEigen(buffer_.lookupTransform(map_frame_, source, stamp,
                                                        tf2::durationFromSec(timeout_)));
  }
  void onCloud(const sensor_msgs::msg::PointCloud2 & msg)
  {
    const rclcpp::Time stamp(msg.header.stamp);
    const double at = stamp.seconds();
    const double clock = now().seconds();
    if (last_clock_ && clock < *last_clock_) {
      last_.reset();
      tracker_->clear();
      freeze_until_ = 0.;
    }
    last_clock_ = clock;
    const double dt = last_ ? at - *last_ : std::numeric_limits<double>::infinity();
    if (dt <= 0 || (hz_ > 0 && dt < .95 / hz_) || (lag_ > 0 && clock - at > lag_)) {
      return;
    }
    if (require_map_ && !grid_.valid()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for occupancy map");
      return;
    }
    Eigen::Isometry3d cloud_tf, model_tf;
    Eigen::Vector2d robot;
    try {
      cloud_tf = lookup(msg.header.frame_id, stamp);
      robot = lookup(base_frame_, stamp).translation().head<2>();
      model_tf = lidar_frame_.empty() || lidar_frame_ == msg.header.frame_id ?
        cloud_tf : lookup(lidar_frame_, stamp);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "TF: %s", e.what());
      return;
    }
    std::vector<LidarPoint> points;
    try {
      points = filterCloud(msg, cloud_tf, model_tf.inverse() * cloud_tf, robot, grid_, filter_);
    } catch (const std::invalid_argument & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Cloud: %s", e.what());
      return;
    }
    auto boxes = detector_->detect(points);
    for (Box & box : boxes) {
      box.center = model_tf * box.center;
      box.orientation = Eigen::Quaterniond(model_tf.rotation()) * box.orientation;
    }
    if (last_ && dt < .5 && (robot - last_robot_).norm() > pose_jump_ + v_cap_ * dt) {
      tracker_->clear();
      freeze_until_ = at + freeze_duration_;
    }
    last_ = at;
    last_robot_ = robot;
    const auto & tracks = tracker_->update(boxes, at, at < freeze_until_);
    auto header = msg.header;
    header.frame_id = map_frame_;
    markers_->publish(makeMarkers(header, tracks, lifetime_, visible_));
  }
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  DistanceGrid grid_;
  FilterParams filter_;
  std::string map_frame_, base_frame_, lidar_frame_;
  int threshold_;
  bool require_map_;
  double hz_, lag_, timeout_, pose_jump_, freeze_duration_, lifetime_, v_cap_, freeze_until_ = 0.;
  std::optional<double> last_, last_clock_;
  Eigen::Vector2d last_robot_ = Eigen::Vector2d::Zero();
  std::set<int> visible_;
  std::unique_ptr<Tracker> tracker_;
  std::unique_ptr<CenterPoint> detector_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_;
};
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<mmdetection3d_tracker::TrackerNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("mmdetection3d_tracker"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
