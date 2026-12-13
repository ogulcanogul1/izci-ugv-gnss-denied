#ifndef IZCI_NAVIGATION__GRID_SEARCH_PLANNER_HPP_
#define IZCI_NAVIGATION__GRID_SEARCH_PLANNER_HPP_

#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_core/global_planner.hpp>
#include <nav2_costmap_2d/costmap_2d.hpp>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <nav2_util/lifecycle_node.hpp>
#include <nav_msgs/msg/grid_cells.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <tf2_ros/buffer.h>

namespace izci_navigation
{

struct GridPlannerParams
{
  std::string algorithm{"astar"};   // "bfs", "dijkstra", "astar"
  double heuristic_weight{1.0};    // 1.0 = optimal A*, 0.0 = Dijkstra
  double cost_penalty_weight{2.5}; // Koridor ortalaması için enflasyon maliyet çarpanı
  bool allow_unknown{true};        // cost == 255 hücrelerine izin
  bool use_eight_connected{true};  // 8-komşuluk (1 ve sqrt(2))
};

struct GridSearchOutput
{
  bool found{false};
  std::vector<std::pair<int, int>> grid_path;
  std::vector<std::pair<int, int>> explored_cells;
  size_t expanded_nodes{0};
  double total_path_cost{0.0};
  double planning_time_ms{0.0};
};

// Saf ızgara arama çekirdeği (Nav2 sunucusu olmadan milisaniyede GTest edilebilir)
GridSearchOutput runCostmapGridSearch(
  const unsigned char * costmap_data,
  unsigned int size_x,
  unsigned int size_y,
  int start_x,
  int start_y,
  int goal_x,
  int goal_y,
  const GridPlannerParams & params,
  const std::function<bool()> & cancel_checker = nullptr);

class GridSearchPlanner : public nav2_core::GlobalPlanner
{
public:
  GridSearchPlanner() = default;
  ~GridSearchPlanner() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  // ROS 2 Jazzy zorunlu 3 parametreli imza
  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancel_checker) override;

private:
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::string name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  std::string global_frame_{"map"};
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Logger logger_{rclcpp::get_logger("GridSearchPlanner")};

  GridPlannerParams params_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::GridCells>::SharedPtr explored_pub_;
};

}  // namespace izci_navigation

#endif  // IZCI_NAVIGATION__GRID_SEARCH_PLANNER_HPP_
