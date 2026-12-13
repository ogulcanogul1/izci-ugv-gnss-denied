#ifndef IZCI_NAVIGATION__TACTICAL_PURE_PURSUIT_CONTROLLER_HPP_
#define IZCI_NAVIGATION__TACTICAL_PURE_PURSUIT_CONTROLLER_HPP_

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav2_core/controller.hpp>
#include <nav2_core/goal_checker.hpp>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <nav2_util/lifecycle_node.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <tf2_ros/buffer.h>
#include <visualization_msgs/msg/marker_array.hpp>

namespace izci_navigation
{

struct PurePursuitParams
{
  double desired_linear_vel{0.65};
  double min_linear_vel{0.12};
  double max_angular_vel{1.6};
  double min_lookahead_dist{0.35};
  double max_lookahead_dist{1.00};
  double lookahead_time{0.85};
  double rotate_to_heading_angular_vel{1.8};
  double rotate_to_heading_threshold_rad{1.10};
  double curvature_reg_gain{0.60};
  double goal_slowdown_dist{0.50};
  double collision_step_m{0.05};
};

struct PurePursuitOutput
{
  double linear_x{0.0};
  double angular_z{0.0};
  double curvature{0.0};
  double lookahead_dist{0.35};
  bool rotate_in_place{false};
  std::vector<std::pair<double, double>> arc_points_base;
};

// Saf kontrol ve ileri yay çarpışma çekirdeği (engel varsa nav2_core::NoValidControl fırlatır)
PurePursuitOutput computePurePursuitControl(
  double lookahead_x,
  double lookahead_y,
  double goal_dist,
  double max_arc_cost,
  const PurePursuitParams & params,
  const std::function<unsigned char(double, double)> & arc_cost_fn = nullptr);

class TacticalPurePursuitController : public nav2_core::Controller
{
public:
  TacticalPurePursuitController() = default;
  ~TacticalPurePursuitController() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  void setPlan(const nav_msgs::msg::Path & path) override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

private:
  void publishDebugMarkers(
    double lx,
    double ly,
    const PurePursuitOutput & out,
    const rclcpp::Time & stamp);

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("TacticalPurePursuitController")};

  PurePursuitParams params_;
  double base_desired_linear_vel_{0.65};
  nav_msgs::msg::Path global_plan_;

  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>::SharedPtr debug_pub_;
};

}  // namespace izci_navigation

#endif  // IZCI_NAVIGATION__TACTICAL_PURE_PURSUIT_CONTROLLER_HPP_
