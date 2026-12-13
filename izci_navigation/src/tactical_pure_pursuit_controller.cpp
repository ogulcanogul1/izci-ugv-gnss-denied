#include "izci_navigation/tactical_pure_pursuit_controller.hpp"

#include <algorithm>
#include <cmath>
#include <mutex>

#include <geometry_msgs/msg/point.hpp>
#include <nav2_core/controller_exceptions.hpp>
#include <nav2_util/node_utils.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace izci_navigation
{

PurePursuitOutput computePurePursuitControl(
  double lookahead_x,
  double lookahead_y,
  double goal_dist,
  double max_arc_cost,
  const PurePursuitParams & params,
  const std::function<unsigned char(double, double)> & arc_cost_fn)
{
  PurePursuitOutput out;
  const double ld = std::hypot(lookahead_x, lookahead_y);
  out.lookahead_dist = ld;
  if (ld < 1e-6) {
    return out;
  }

  const double alpha = std::atan2(lookahead_y, lookahead_x);
  if (std::abs(alpha) > params.rotate_to_heading_threshold_rad) {
    out.rotate_in_place = true;
    out.linear_x = 0.0;
    out.angular_z = std::clamp(
      params.rotate_to_heading_angular_vel * alpha,
      -params.max_angular_vel,
      params.max_angular_vel);
    return out;
  }

  out.curvature = (2.0 * lookahead_y) / (ld * ld);
  const double v_curv = params.desired_linear_vel /
    (1.0 + params.curvature_reg_gain * std::abs(out.curvature));
  const double clamped_cost = std::clamp(max_arc_cost, 0.0, 252.0);
  const double v_cost = v_curv * (1.0 - 0.60 * (clamped_cost / 252.0));

  double v_final = v_cost;
  if (goal_dist < params.goal_slowdown_dist) {
    v_final = std::max(params.min_linear_vel, v_cost * (goal_dist / params.goal_slowdown_dist));
  }

  out.linear_x = v_final;
  out.angular_z = std::clamp(
    v_final * out.curvature, -params.max_angular_vel, params.max_angular_vel);

  const double check_limit = std::min(ld, std::max(params.collision_step_m, goal_dist));
  const double ds = std::max(0.01, params.collision_step_m);
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  out.arc_points_base.emplace_back(0.0, 0.0);

  for (double s = ds; s <= check_limit + 1e-6; s += ds) {
    const double dtheta = out.curvature * ds;
    x += ds * std::cos(theta + 0.5 * dtheta);
    y += ds * std::sin(theta + 0.5 * dtheta);
    theta += dtheta;
    out.arc_points_base.emplace_back(x, y);

    if (arc_cost_fn) {
      const unsigned char c = arc_cost_fn(x, y);
      if (c >= 253 && c != 255) {
        throw nav2_core::NoValidControl(
                "TacticalPurePursuit: ileri yay uzerinde engel tespit edildi, yeniden planlama tetikleniyor!");
      }
    }
  }

  return out;
}

void TacticalPurePursuitController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("TacticalPurePursuitController: parent node lock failed");
  }

  name_ = std::move(name);
  tf_ = std::move(tf);
  costmap_ros_ = std::move(costmap_ros);
  clock_ = node->get_clock();
  logger_ = node->get_logger();

  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".desired_linear_vel", rclcpp::ParameterValue(0.65));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".min_linear_vel", rclcpp::ParameterValue(0.12));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".max_angular_vel", rclcpp::ParameterValue(1.6));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".min_lookahead_dist", rclcpp::ParameterValue(0.35));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".max_lookahead_dist", rclcpp::ParameterValue(1.00));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".lookahead_time", rclcpp::ParameterValue(0.85));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".curvature_reg_gain", rclcpp::ParameterValue(0.60));

  node->get_parameter(name_ + ".desired_linear_vel", params_.desired_linear_vel);
  node->get_parameter(name_ + ".min_linear_vel", params_.min_linear_vel);
  node->get_parameter(name_ + ".max_angular_vel", params_.max_angular_vel);
  node->get_parameter(name_ + ".min_lookahead_dist", params_.min_lookahead_dist);
  node->get_parameter(name_ + ".max_lookahead_dist", params_.max_lookahead_dist);
  node->get_parameter(name_ + ".lookahead_time", params_.lookahead_time);
  node->get_parameter(name_ + ".curvature_reg_gain", params_.curvature_reg_gain);
  base_desired_linear_vel_ = params_.desired_linear_vel;

  debug_pub_ = node->create_publisher<visualization_msgs::msg::MarkerArray>(
    "/izci/controller_debug_markers", rclcpp::QoS(10));

  RCLCPP_INFO(
    logger_,
    "TacticalPurePursuitController (%s) configured: v_des=%.2f, Ld=[%.2f, %.2f], k_kappa=%.2f",
    name_.c_str(), params_.desired_linear_vel,
    params_.min_lookahead_dist, params_.max_lookahead_dist, params_.curvature_reg_gain);
}

void TacticalPurePursuitController::cleanup()
{
  debug_pub_.reset();
  global_plan_.poses.clear();
}

void TacticalPurePursuitController::activate()
{
  if (debug_pub_) {
    debug_pub_->on_activate();
  }
}

void TacticalPurePursuitController::deactivate()
{
  if (debug_pub_) {
    debug_pub_->on_deactivate();
  }
}

void TacticalPurePursuitController::setPlan(const nav_msgs::msg::Path & path)
{
  global_plan_ = path;
}

void TacticalPurePursuitController::setSpeedLimit(
  const double & speed_limit, const bool & percentage)
{
  if (speed_limit <= 0.0) {
    params_.desired_linear_vel = base_desired_linear_vel_;
  } else if (percentage) {
    params_.desired_linear_vel = base_desired_linear_vel_ * (speed_limit / 100.0);
  } else {
    params_.desired_linear_vel = std::min(base_desired_linear_vel_, speed_limit);
  }
}

geometry_msgs::msg::TwistStamped TacticalPurePursuitController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * /*goal_checker*/)
{
  if (global_plan_.poses.empty()) {
    throw nav2_core::NoValidControl("TacticalPurePursuit: global_plan bos!");
  }

  const std::string base_frame = costmap_ros_->getBaseFrameID();
  const std::string costmap_frame = costmap_ros_->getGlobalFrameID();

  const double ld_target = std::clamp(
    params_.lookahead_time * std::abs(velocity.linear.x),
    params_.min_lookahead_dist,
    params_.max_lookahead_dist);

  // Robotun pozisyonundan planı base_frame çerçevesine dönüştür
  double rx = pose.pose.position.x;
  double ry = pose.pose.position.y;
  tf2::Quaternion rq(
    pose.pose.orientation.x, pose.pose.orientation.y,
    pose.pose.orientation.z, pose.pose.orientation.w);
  double r_roll = 0.0, r_pitch = 0.0, r_yaw = 0.0;
  tf2::Matrix3x3(rq).getRPY(r_roll, r_pitch, r_yaw);

  auto to_base = [&](const geometry_msgs::msg::PoseStamped & p_in, double & bx, double & by) {
      geometry_msgs::msg::PoseStamped p_tf = p_in;
      if (p_in.header.frame_id != pose.header.frame_id && !p_in.header.frame_id.empty()) {
        try {
          geometry_msgs::msg::PoseStamped p_latest = p_in;
          p_latest.header.stamp = rclcpp::Time(0, 0, clock_->get_clock_type());
          tf_->transform(p_latest, p_tf, pose.header.frame_id, tf2::durationFromSec(0.05));
        } catch (const tf2::TransformException & ex) {
          throw nav2_core::ControllerTFError(ex.what());
        }
      }
      const double dx = p_tf.pose.position.x - rx;
      const double dy = p_tf.pose.position.y - ry;
      const double c = std::cos(-r_yaw);
      const double s = std::sin(-r_yaw);
      bx = dx * c - dy * s;
      by = dx * s + dy * c;
    };

  double lx = 0.0, ly = 0.0;
  bool found_lookahead = false;
  for (const auto & p : global_plan_.poses) {
    double bx = 0.0, by = 0.0;
    to_base(p, bx, by);
    if (std::hypot(bx, by) >= ld_target) {
      lx = bx;
      ly = by;
      found_lookahead = true;
      break;
    }
  }

  double goal_bx = 0.0, goal_by = 0.0;
  to_base(global_plan_.poses.back(), goal_bx, goal_by);
  const double goal_dist = std::hypot(goal_bx, goal_by);
  if (!found_lookahead) {
    lx = goal_bx;
    ly = goal_by;
  }

  // local_costmap üzerinde yay sorgulama lambda'sı
  nav2_costmap_2d::Costmap2D * costmap = costmap_ros_->getCostmap();
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap->getMutex()));

  double max_arc_cost = 0.0;
  auto arc_cost_fn = [&](double bx, double by) -> unsigned char {
      geometry_msgs::msg::PoseStamped b_pose;
      b_pose.header.frame_id = base_frame;
      b_pose.header.stamp = rclcpp::Time(0, 0, clock_->get_clock_type());
      b_pose.pose.position.x = bx;
      b_pose.pose.position.y = by;
      b_pose.pose.orientation.w = 1.0;

      geometry_msgs::msg::PoseStamped c_pose = b_pose;
      if (base_frame != costmap_frame) {
        try {
          tf_->transform(b_pose, c_pose, costmap_frame, tf2::durationFromSec(0.05));
        } catch (const tf2::TransformException &) {
          return 0;
        }
      }
      unsigned int mx = 0, my = 0;
      if (!costmap->worldToMap(c_pose.pose.position.x, c_pose.pose.position.y, mx, my)) {
        return 0;
      }
      const unsigned char cost = costmap->getCost(mx, my);
      if (cost != 255) {
        max_arc_cost = std::max(max_arc_cost, static_cast<double>(cost));
      }
      return cost;
    };

  // İlk geçişte yay maliyetini ölç ve çarpışma kontrolü yap
  const PurePursuitOutput pre = computePurePursuitControl(
    lx, ly, goal_dist, 0.0, params_, arc_cost_fn);
  const PurePursuitOutput final_out = computePurePursuitControl(
    lx, ly, goal_dist, max_arc_cost, params_, arc_cost_fn);
  (void)pre;

  lock.unlock();

  if (debug_pub_ && debug_pub_->is_activated()) {
    publishDebugMarkers(lx, ly, final_out, clock_->now());
  }

  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = clock_->now();
  cmd.header.frame_id = base_frame;
  cmd.twist.linear.x = final_out.linear_x;
  cmd.twist.angular.z = final_out.angular_z;
  return cmd;
}

void TacticalPurePursuitController::publishDebugMarkers(
  double lx,
  double ly,
  const PurePursuitOutput & out,
  const rclcpp::Time & stamp)
{
  visualization_msgs::msg::MarkerArray array;

  visualization_msgs::msg::Marker sphere;
  sphere.header.frame_id = costmap_ros_->getBaseFrameID();
  sphere.header.stamp = stamp;
  sphere.ns = "lookahead_point";
  sphere.id = 0;
  sphere.type = visualization_msgs::msg::Marker::SPHERE;
  sphere.action = visualization_msgs::msg::Marker::ADD;
  sphere.pose.position.x = lx;
  sphere.pose.position.y = ly;
  sphere.pose.position.z = 0.08;
  sphere.pose.orientation.w = 1.0;
  sphere.scale.x = 0.14;
  sphere.scale.y = 0.14;
  sphere.scale.z = 0.14;
  sphere.color.a = 0.95F;
  sphere.color.r = 0.1F;
  sphere.color.g = 0.6F;
  sphere.color.b = 1.0F;
  array.markers.push_back(sphere);

  visualization_msgs::msg::Marker arc;
  arc.header = sphere.header;
  arc.ns = "forward_arc";
  arc.id = 1;
  arc.type = visualization_msgs::msg::Marker::LINE_STRIP;
  arc.action = visualization_msgs::msg::Marker::ADD;
  arc.scale.x = 0.03;
  arc.color.a = 0.9F;
  arc.color.r = 0.1F;
  arc.color.g = 0.95F;
  arc.color.b = 0.3F;
  for (const auto & pt : out.arc_points_base) {
    geometry_msgs::msg::Point p;
    p.x = pt.first;
    p.y = pt.second;
    p.z = 0.04;
    arc.points.push_back(p);
  }
  array.markers.push_back(arc);

  debug_pub_->publish(array);
}

}  // namespace izci_navigation

PLUGINLIB_EXPORT_CLASS(izci_navigation::TacticalPurePursuitController, nav2_core::Controller)
