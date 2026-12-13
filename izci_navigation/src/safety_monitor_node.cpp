#include "izci_navigation/safety_monitor_node.hpp"

#include <algorithm>
#include <cmath>
#include <functional>

#include <geometry_msgs/msg/point.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace izci_navigation
{

namespace
{
constexpr double kTwoPi = 2.0 * M_PI;

std::string stateToString(SafetyState state)
{
  switch (state) {
    case SafetyState::DANGER:
      return "DANGER";
    case SafetyState::WARNING:
      return "WARNING";
    case SafetyState::FREE:
    default:
      return "FREE";
  }
}

void setMarkerColor(visualization_msgs::msg::Marker & marker, SafetyState state, float alpha)
{
  marker.color.a = alpha;
  if (state == SafetyState::DANGER) {
    marker.color.r = 1.0F;
    marker.color.g = 0.1F;
    marker.color.b = 0.1F;
  } else if (state == SafetyState::WARNING) {
    marker.color.r = 1.0F;
    marker.color.g = 0.8F;
    marker.color.b = 0.0F;
  } else {
    marker.color.r = 0.1F;
    marker.color.g = 0.9F;
    marker.color.b = 0.2F;
  }
}

visualization_msgs::msg::Marker makeRingMarker(
  int id,
  double radius_m,
  const rclcpp::Time & stamp,
  SafetyState state,
  bool is_danger_ring)
{
  visualization_msgs::msg::Marker ring;
  ring.header.frame_id = "base_footprint";
  ring.header.stamp = stamp;
  ring.ns = "safety_rings";
  ring.id = id;
  ring.type = visualization_msgs::msg::Marker::LINE_STRIP;
  ring.action = visualization_msgs::msg::Marker::ADD;
  ring.scale.x = is_danger_ring ? 0.03 : 0.02;

  if (is_danger_ring) {
    setMarkerColor(ring, state == SafetyState::DANGER ? SafetyState::DANGER : SafetyState::FREE, 0.9F);
    if (state != SafetyState::DANGER) {
      ring.color.r = 0.9F;
      ring.color.g = 0.2F;
      ring.color.b = 0.2F;
    }
  } else {
    setMarkerColor(ring, state, 0.75F);
  }

  constexpr int kSegments = 48;
  ring.points.reserve(kSegments + 1);
  for (int i = 0; i <= kSegments; ++i) {
    const double angle = kTwoPi * static_cast<double>(i) / static_cast<double>(kSegments);
    geometry_msgs::msg::Point p;
    p.x = radius_m * std::cos(angle);
    p.y = radius_m * std::sin(angle);
    p.z = 0.02;
    ring.points.push_back(p);
  }
  return ring;
}
}  // namespace

SafetyEvalResult evaluateLaserSafety(
  const std::vector<float> & ranges,
  float angle_min,
  float angle_increment,
  float range_min,
  float range_max,
  double lidar_x_offset_m,
  double current_vx_mps,
  double base_danger_m,
  double base_warning_m,
  double reaction_time_sec)
{
  SafetyEvalResult result;
  const double speed_expansion = reaction_time_sec * std::max(0.0, current_vx_mps);
  result.effective_danger_radius_m = base_danger_m + speed_expansion;
  result.effective_warning_radius_m = base_warning_m + speed_expansion;

  for (size_t i = 0; i < ranges.size(); ++i) {
    const float r = ranges[i];
    if (!std::isfinite(r) || r < range_min || r > range_max) {
      continue;
    }

    const double theta = static_cast<double>(angle_min) +
      static_cast<double>(i) * static_cast<double>(angle_increment);
    const double x_base = static_cast<double>(r) * std::cos(theta) + lidar_x_offset_m;
    const double y_base = static_cast<double>(r) * std::sin(theta);
    const double d_base = std::hypot(x_base, y_base);

    if (d_base < result.min_distance_m) {
      result.min_distance_m = d_base;
      result.closest_x_base = x_base;
      result.closest_y_base = y_base;
    }
  }

  if (result.min_distance_m <= result.effective_danger_radius_m) {
    result.state = SafetyState::DANGER;
  } else if (result.min_distance_m <= result.effective_warning_radius_m) {
    result.state = SafetyState::WARNING;
  } else {
    result.state = SafetyState::FREE;
  }

  return result;
}

SafetyMonitorNode::SafetyMonitorNode(const rclcpp::NodeOptions & options)
: rclcpp_lifecycle::LifecycleNode("safety_monitor", options)
{
  declare_parameter<double>("danger_radius_m", 0.45);
  declare_parameter<double>("warning_radius_m", 0.90);
  declare_parameter<double>("reaction_time_sec", 0.35);
  declare_parameter<double>("lidar_x_offset_m", 0.100);
}

SafetyMonitorNode::CallbackReturn SafetyMonitorNode::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  danger_radius_m_ = get_parameter("danger_radius_m").as_double();
  warning_radius_m_ = get_parameter("warning_radius_m").as_double();
  reaction_time_sec_ = get_parameter("reaction_time_sec").as_double();
  lidar_x_offset_m_ = get_parameter("lidar_x_offset_m").as_double();

  stop_pub_ = create_publisher<std_msgs::msg::Bool>("/izci/safety_stop", rclcpp::QoS(10));
  state_pub_ = create_publisher<std_msgs::msg::String>("/izci/safety_state", rclcpp::QoS(10));
  marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
    "/izci/safety_zones", rclcpp::QoS(10));

  RCLCPP_INFO(
    get_logger(),
    "SafetyMonitor configured (d_danger=%.2f m, d_warn=%.2f m, t_react=%.2f s, x_off=%.3f m)",
    danger_radius_m_, warning_radius_m_, reaction_time_sec_, lidar_x_offset_m_);
  return CallbackReturn::SUCCESS;
}

SafetyMonitorNode::CallbackReturn SafetyMonitorNode::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  stop_pub_->on_activate();
  state_pub_->on_activate();
  marker_pub_->on_activate();

  scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan",
    rclcpp::SensorDataQoS(),
    std::bind(&SafetyMonitorNode::scanCallback, this, std::placeholders::_1));

  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "/odometry/filtered",
    rclcpp::QoS(10),
    std::bind(&SafetyMonitorNode::odomCallback, this, std::placeholders::_1));

  RCLCPP_INFO(get_logger(), "SafetyMonitor ACTIVE");
  return CallbackReturn::SUCCESS;
}

SafetyMonitorNode::CallbackReturn SafetyMonitorNode::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  scan_sub_.reset();
  odom_sub_.reset();

  if (stop_pub_ && stop_pub_->is_activated()) {
    std_msgs::msg::Bool unlock_msg;
    unlock_msg.data = false;
    stop_pub_->publish(unlock_msg);
  }

  if (stop_pub_) {stop_pub_->on_deactivate();}
  if (state_pub_) {state_pub_->on_deactivate();}
  if (marker_pub_) {marker_pub_->on_deactivate();}

  RCLCPP_INFO(get_logger(), "SafetyMonitor INACTIVE");
  return CallbackReturn::SUCCESS;
}

SafetyMonitorNode::CallbackReturn SafetyMonitorNode::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  scan_sub_.reset();
  odom_sub_.reset();
  stop_pub_.reset();
  state_pub_.reset();
  marker_pub_.reset();
  current_vx_mps_ = 0.0;
  return CallbackReturn::SUCCESS;
}

SafetyMonitorNode::CallbackReturn SafetyMonitorNode::on_shutdown(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  scan_sub_.reset();
  odom_sub_.reset();
  stop_pub_.reset();
  state_pub_.reset();
  marker_pub_.reset();
  return CallbackReturn::SUCCESS;
}

void SafetyMonitorNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  current_vx_mps_ = msg->twist.twist.linear.x;
}

void SafetyMonitorNode::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  const SafetyEvalResult eval = evaluateLaserSafety(
    msg->ranges,
    msg->angle_min,
    msg->angle_increment,
    msg->range_min,
    msg->range_max,
    lidar_x_offset_m_,
    current_vx_mps_,
    danger_radius_m_,
    warning_radius_m_,
    reaction_time_sec_);

  if (stop_pub_ && stop_pub_->is_activated()) {
    std_msgs::msg::Bool stop_msg;
    stop_msg.data = (eval.state == SafetyState::DANGER);
    stop_pub_->publish(stop_msg);
  }

  if (state_pub_ && state_pub_->is_activated()) {
    std_msgs::msg::String state_msg;
    state_msg.data = stateToString(eval.state);
    state_pub_->publish(state_msg);
  }

  if (marker_pub_ && marker_pub_->is_activated()) {
    publishMarkers(eval, rclcpp::Time(msg->header.stamp));
  }
}

void SafetyMonitorNode::publishMarkers(const SafetyEvalResult & eval, const rclcpp::Time & stamp)
{
  visualization_msgs::msg::MarkerArray array;
  array.markers.push_back(
    makeRingMarker(0, eval.effective_danger_radius_m, stamp, eval.state, true));
  array.markers.push_back(
    makeRingMarker(1, eval.effective_warning_radius_m, stamp, eval.state, false));

  visualization_msgs::msg::Marker arrow;
  arrow.header.frame_id = "base_footprint";
  arrow.header.stamp = stamp;
  arrow.ns = "closest_obstacle";
  arrow.id = 2;
  arrow.type = visualization_msgs::msg::Marker::ARROW;

  if (std::isfinite(eval.min_distance_m)) {
    arrow.action = visualization_msgs::msg::Marker::ADD;
    arrow.scale.x = 0.025;
    arrow.scale.y = 0.05;
    arrow.scale.z = 0.08;
    setMarkerColor(arrow, eval.state, 0.95F);

    geometry_msgs::msg::Point start_pt;
    start_pt.x = 0.0;
    start_pt.y = 0.0;
    start_pt.z = 0.05;
    geometry_msgs::msg::Point end_pt;
    end_pt.x = eval.closest_x_base;
    end_pt.y = eval.closest_y_base;
    end_pt.z = 0.05;
    arrow.points = {start_pt, end_pt};
  } else {
    arrow.action = visualization_msgs::msg::Marker::DELETE;
  }

  array.markers.push_back(arrow);
  marker_pub_->publish(array);
}

}  // namespace izci_navigation

RCLCPP_COMPONENTS_REGISTER_NODE(izci_navigation::SafetyMonitorNode)
