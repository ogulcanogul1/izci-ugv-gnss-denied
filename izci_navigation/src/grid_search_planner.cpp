#include "izci_navigation/grid_search_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <mutex>
#include <queue>

#include <geometry_msgs/msg/point.hpp>
#include <nav2_core/planner_exceptions.hpp>
#include <nav2_util/node_utils.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/LinearMath/Quaternion.h>

namespace izci_navigation
{

namespace
{

constexpr unsigned char kCostInscribed = 253;
constexpr unsigned char kCostLethal = 254;
constexpr unsigned char kCostUnknown = 255;

inline bool isTraversable(unsigned char cost, bool allow_unknown)
{
  if (cost == kCostLethal || cost == kCostInscribed) {
    return false;
  }
  if (cost == kCostUnknown && !allow_unknown) {
    return false;
  }
  return true;
}

inline double effectiveCellCost(unsigned char cost)
{
  if (cost == kCostUnknown) {
    return 128.0;
  }
  return static_cast<double>(cost);
}

inline double computeHeuristic(
  int x, int y, int gx, int gy, const GridPlannerParams & params)
{
  if (params.algorithm != "astar" || params.heuristic_weight <= 0.0) {
    return 0.0;
  }
  const double dx = static_cast<double>(std::abs(gx - x));
  const double dy = static_cast<double>(std::abs(gy - y));
  const double base_h = params.use_eight_connected ?
    (std::max(dx, dy) + (M_SQRT2 - 1.0) * std::min(dx, dy)) :
    (dx + dy);
  return params.heuristic_weight * base_h;
}

struct QueueNode
{
  double f_score;
  int index;
  bool operator>(const QueueNode & other) const
  {
    return f_score > other.f_score;
  }
};

}  // namespace

GridSearchOutput runCostmapGridSearch(
  const unsigned char * costmap_data,
  unsigned int size_x,
  unsigned int size_y,
  int start_x,
  int start_y,
  int goal_x,
  int goal_y,
  const GridPlannerParams & params,
  const std::function<bool()> & cancel_checker)
{
  const auto t_start = std::chrono::steady_clock::now();
  GridSearchOutput output;

  const int sx = static_cast<int>(size_x);
  const int sy = static_cast<int>(size_y);
  auto in_bounds = [sx, sy](int x, int y) {
      return x >= 0 && x < sx && y >= 0 && y < sy;
    };

  if (!costmap_data || !in_bounds(start_x, start_y) || !in_bounds(goal_x, goal_y)) {
    return output;
  }

  auto to_idx = [sx](int x, int y) {return y * sx + x;};
  const int start_idx = to_idx(start_x, start_y);
  const int goal_idx = to_idx(goal_x, goal_y);

  if (!isTraversable(costmap_data[start_idx], params.allow_unknown) ||
    !isTraversable(costmap_data[goal_idx], params.allow_unknown))
  {
    return output;
  }

  const size_t total_cells = static_cast<size_t>(size_x) * static_cast<size_t>(size_y);
  const double inf = std::numeric_limits<double>::infinity();
  std::vector<double> g_score(total_cells, inf);
  std::vector<int> parent(total_cells, -1);
  std::vector<bool> closed(total_cells, false);

  static constexpr int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  static constexpr int kDy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  const int num_dirs = params.use_eight_connected ? 8 : 4;

  g_score[start_idx] = 0.0;

  if (params.algorithm == "bfs") {
    std::queue<int> fifo;
    fifo.push(start_idx);
    closed[start_idx] = true;

    while (!fifo.empty()) {
      if (cancel_checker && (output.expanded_nodes % 256 == 0) && cancel_checker()) {
        return output;
      }

      const int curr = fifo.front();
      fifo.pop();
      ++output.expanded_nodes;

      const int cx = curr % sx;
      const int cy = curr / sx;
      output.explored_cells.emplace_back(cx, cy);

      if (curr == goal_idx) {
        output.found = true;
        break;
      }

      for (int d = 0; d < num_dirs; ++d) {
        const int nx = cx + kDx[d];
        const int ny = cy + kDy[d];
        if (!in_bounds(nx, ny)) {
          continue;
        }
        const int n_idx = to_idx(nx, ny);
        if (closed[n_idx] || !isTraversable(costmap_data[n_idx], params.allow_unknown)) {
          continue;
        }
        if (kDx[d] != 0 && kDy[d] != 0) {
          if (!isTraversable(costmap_data[to_idx(cx + kDx[d], cy)], params.allow_unknown) ||
            !isTraversable(costmap_data[to_idx(cx, cy + kDy[d])], params.allow_unknown))
          {
            continue;
          }
        }

        closed[n_idx] = true;
        parent[n_idx] = curr;
        const double step_dist = (kDx[d] != 0 && kDy[d] != 0) ? M_SQRT2 : 1.0;
        g_score[n_idx] = g_score[curr] + step_dist;
        fifo.push(n_idx);
      }
    }
  } else {
    std::priority_queue<QueueNode, std::vector<QueueNode>, std::greater<QueueNode>> pq;
    pq.push(QueueNode{computeHeuristic(start_x, start_y, goal_x, goal_y, params), start_idx});

    while (!pq.empty()) {
      if (cancel_checker && (output.expanded_nodes % 256 == 0) && cancel_checker()) {
        return output;
      }

      const QueueNode top = pq.top();
      pq.pop();
      const int curr = top.index;
      if (closed[curr]) {
        continue;
      }
      closed[curr] = true;
      ++output.expanded_nodes;

      const int cx = curr % sx;
      const int cy = curr / sx;
      output.explored_cells.emplace_back(cx, cy);

      if (curr == goal_idx) {
        output.found = true;
        break;
      }

      for (int d = 0; d < num_dirs; ++d) {
        const int nx = cx + kDx[d];
        const int ny = cy + kDy[d];
        if (!in_bounds(nx, ny)) {
          continue;
        }
        const int n_idx = to_idx(nx, ny);
        if (closed[n_idx] || !isTraversable(costmap_data[n_idx], params.allow_unknown)) {
          continue;
        }
        if (kDx[d] != 0 && kDy[d] != 0) {
          if (!isTraversable(costmap_data[to_idx(cx + kDx[d], cy)], params.allow_unknown) ||
            !isTraversable(costmap_data[to_idx(cx, cy + kDy[d])], params.allow_unknown))
          {
            continue;
          }
        }

        const double step_dist = (kDx[d] != 0 && kDy[d] != 0) ? M_SQRT2 : 1.0;
        const double penalty = 1.0 + params.cost_penalty_weight *
          (effectiveCellCost(costmap_data[n_idx]) / 252.0);
        const double tentative_g = g_score[curr] + step_dist * penalty;

        if (tentative_g < g_score[n_idx]) {
          g_score[n_idx] = tentative_g;
          parent[n_idx] = curr;
          const double f = tentative_g + computeHeuristic(nx, ny, goal_x, goal_y, params);
          pq.push(QueueNode{f, n_idx});
        }
      }
    }
  }

  if (output.found) {
    output.total_path_cost = g_score[goal_idx];
    for (int curr = goal_idx; curr != -1; curr = parent[curr]) {
      output.grid_path.emplace_back(curr % sx, curr / sx);
    }
    std::reverse(output.grid_path.begin(), output.grid_path.end());
  }

  const auto t_end = std::chrono::steady_clock::now();
  output.planning_time_ms =
    std::chrono::duration<double, std::milli>(t_end - t_start).count();
  return output;
}

void GridSearchPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("GridSearchPlanner: parent node lock failed");
  }

  name_ = std::move(name);
  tf_ = std::move(tf);
  costmap_ros_ = std::move(costmap_ros);
  costmap_ = costmap_ros_->getCostmap();
  global_frame_ = costmap_ros_->getGlobalFrameID();
  clock_ = node->get_clock();
  logger_ = node->get_logger();

  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".algorithm", rclcpp::ParameterValue("astar"));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".heuristic_weight", rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".cost_penalty_weight", rclcpp::ParameterValue(2.5));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".allow_unknown", rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".use_eight_connected", rclcpp::ParameterValue(true));

  node->get_parameter(name_ + ".algorithm", params_.algorithm);
  node->get_parameter(name_ + ".heuristic_weight", params_.heuristic_weight);
  node->get_parameter(name_ + ".cost_penalty_weight", params_.cost_penalty_weight);
  node->get_parameter(name_ + ".allow_unknown", params_.allow_unknown);
  node->get_parameter(name_ + ".use_eight_connected", params_.use_eight_connected);

  explored_pub_ = node->create_publisher<nav_msgs::msg::GridCells>(
    "/izci/planner_explored_cells", rclcpp::QoS(1));

  RCLCPP_INFO(
    logger_,
    "GridSearchPlanner (%s) configured: algo=%s, w_h=%.2f, w_cost=%.2f",
    name_.c_str(), params_.algorithm.c_str(),
    params_.heuristic_weight, params_.cost_penalty_weight);
}

void GridSearchPlanner::cleanup()
{
  explored_pub_.reset();
}

void GridSearchPlanner::activate()
{
  if (explored_pub_) {
    explored_pub_->on_activate();
  }
}

void GridSearchPlanner::deactivate()
{
  if (explored_pub_) {
    explored_pub_->on_deactivate();
  }
}

nav_msgs::msg::Path GridSearchPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  std::function<bool()> cancel_checker)
{
  unsigned int mx_start = 0, my_start = 0;
  unsigned int mx_goal = 0, my_goal = 0;
  double resolution = 0.05;
  GridSearchOutput search_out;

  {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap_->getMutex()));
    resolution = costmap_->getResolution();

    if (!costmap_->worldToMap(start.pose.position.x, start.pose.position.y, mx_start, my_start)) {
      throw nav2_core::NoValidPathCouldBeFound(
              "GridSearchPlanner: start pose is outside global costmap");
    }
    if (!costmap_->worldToMap(goal.pose.position.x, goal.pose.position.y, mx_goal, my_goal)) {
      throw nav2_core::NoValidPathCouldBeFound(
              "GridSearchPlanner: goal pose is outside global costmap");
    }

    search_out = runCostmapGridSearch(
      costmap_->getCharMap(),
      costmap_->getSizeInCellsX(),
      costmap_->getSizeInCellsY(),
      static_cast<int>(mx_start),
      static_cast<int>(my_start),
      static_cast<int>(mx_goal),
      static_cast<int>(my_goal),
      params_,
      cancel_checker);
  }

  if (cancel_checker && cancel_checker()) {
    throw nav2_core::PlannerCancelled("GridSearchPlanner: planlama iptal edildi");
  }

  if (!search_out.found || search_out.grid_path.empty()) {
    throw nav2_core::NoValidPathCouldBeFound(
            "GridSearchPlanner: hedefe gecerli yol bulamadi");
  }

  if (explored_pub_ && explored_pub_->is_activated()) {
    nav_msgs::msg::GridCells cells_msg;
    cells_msg.header.stamp = clock_->now();
    cells_msg.header.frame_id = global_frame_;
    cells_msg.cell_width = static_cast<float>(resolution);
    cells_msg.cell_height = static_cast<float>(resolution);
    cells_msg.cells.reserve(search_out.explored_cells.size());
    for (const auto & cell : search_out.explored_cells) {
      double wx = 0.0, wy = 0.0;
      costmap_->mapToWorld(
        static_cast<unsigned int>(cell.first),
        static_cast<unsigned int>(cell.second),
        wx, wy);
      geometry_msgs::msg::Point pt;
      pt.x = wx;
      pt.y = wy;
      pt.z = 0.02;
      cells_msg.cells.push_back(pt);
    }
    explored_pub_->publish(cells_msg);
  }

  nav_msgs::msg::Path path;
  path.header.stamp = clock_->now();
  path.header.frame_id = global_frame_;
  path.poses.reserve(search_out.grid_path.size());

  for (size_t i = 0; i < search_out.grid_path.size(); ++i) {
    double wx = 0.0, wy = 0.0;
    costmap_->mapToWorld(
      static_cast<unsigned int>(search_out.grid_path[i].first),
      static_cast<unsigned int>(search_out.grid_path[i].second),
      wx, wy);

    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = wx;
    pose.pose.position.y = wy;
    pose.pose.position.z = 0.0;
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }

  for (size_t i = 0; i + 1 < path.poses.size(); ++i) {
    const double dx = path.poses[i + 1].pose.position.x - path.poses[i].pose.position.x;
    const double dy = path.poses[i + 1].pose.position.y - path.poses[i].pose.position.y;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, std::atan2(dy, dx));
    path.poses[i].pose.orientation.x = q.x();
    path.poses[i].pose.orientation.y = q.y();
    path.poses[i].pose.orientation.z = q.z();
    path.poses[i].pose.orientation.w = q.w();
  }
  path.poses.back().pose.orientation = goal.pose.orientation;

  return path;
}

}  // namespace izci_navigation

PLUGINLIB_EXPORT_CLASS(izci_navigation::GridSearchPlanner, nav2_core::GlobalPlanner)
