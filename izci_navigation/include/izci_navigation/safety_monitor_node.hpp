#ifndef IZCI_NAVIGATION__SAFETY_MONITOR_NODE_HPP_
#define IZCI_NAVIGATION__SAFETY_MONITOR_NODE_HPP_

#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace izci_navigation
{

enum class SafetyState
{
  FREE = 0,
  WARNING = 1,
  DANGER = 2
};

struct SafetyEvalResult
{
  SafetyState state{SafetyState::FREE};
  double min_distance_m{std::numeric_limits<double>::infinity()};
  double closest_x_base{0.0};
  double closest_y_base{0.0};
  double effective_danger_radius_m{0.45};
  double effective_warning_radius_m{0.90};
};

// Saf fonksiyon: her ışını lidar_link (x_offset=+0.10m) -> base_footprint düzlemine taşır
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
  double reaction_time_sec);

class SafetyMonitorNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn =
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  explicit SafetyMonitorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;

private:
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void publishMarkers(const SafetyEvalResult & eval, const rclcpp::Time & stamp);

  double danger_radius_m_{0.45};
  double warning_radius_m_{0.90};
  double reaction_time_sec_{0.35};
  double lidar_x_offset_m_{0.100};
  double current_vx_mps_{0.0};

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Bool>::SharedPtr stop_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
};

}  // namespace izci_navigation

#endif  // IZCI_NAVIGATION__SAFETY_MONITOR_NODE_HPP_
