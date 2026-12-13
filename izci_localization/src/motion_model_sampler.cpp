#include "izci_localization/motion_model_sampler.hpp"

#include <cmath>
#include <functional>

#include <geometry_msgs/msg/pose.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

namespace izci_localization
{

double wrapAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

Pose2D computeMapToOdom(const Pose2D & map_to_base, const Pose2D & odom_to_base)
{
  const double theta_mo = wrapAngle(map_to_base.theta - odom_to_base.theta);
  const double c = std::cos(theta_mo);
  const double s = std::sin(theta_mo);

  Pose2D map_to_odom;
  map_to_odom.x = map_to_base.x - (odom_to_base.x * c - odom_to_base.y * s);
  map_to_odom.y = map_to_base.y - (odom_to_base.x * s + odom_to_base.y * c);
  map_to_odom.theta = theta_mo;
  return map_to_odom;
}

Pose2D sampleOdometryMotionModel(
  const Pose2D & prev_particle,
  const Pose2D & prev_odom,
  const Pose2D & curr_odom,
  const MotionAlphaParams & alphas,
  std::mt19937 & rng)
{
  const double dx = curr_odom.x - prev_odom.x;
  const double dy = curr_odom.y - prev_odom.y;
  const double delta_trans = std::hypot(dx, dy);

  double delta_rot1 = 0.0;
  if (delta_trans >= 1e-4) {
    delta_rot1 = wrapAngle(std::atan2(dy, dx) - prev_odom.theta);
  }
  const double delta_rot2 = wrapAngle(curr_odom.theta - prev_odom.theta - delta_rot1);

  auto sample_normal = [&rng](double stddev) -> double {
      if (stddev <= 0.0) {
        return 0.0;
      }
      std::normal_distribution<double> dist(0.0, stddev);
      return dist(rng);
    };

  const double sigma_rot1 = std::sqrt(
    alphas.alpha1 * delta_rot1 * delta_rot1 + alphas.alpha2 * delta_trans * delta_trans);
  const double sigma_trans = std::sqrt(
    alphas.alpha3 * delta_trans * delta_trans +
    alphas.alpha4 * (delta_rot1 * delta_rot1 + delta_rot2 * delta_rot2));
  const double sigma_rot2 = std::sqrt(
    alphas.alpha1 * delta_rot2 * delta_rot2 + alphas.alpha2 * delta_trans * delta_trans);

  const double hat_rot1 = delta_rot1 - sample_normal(sigma_rot1);
  const double hat_trans = delta_trans - sample_normal(sigma_trans);
  const double hat_rot2 = delta_rot2 - sample_normal(sigma_rot2);

  Pose2D next;
  next.x = prev_particle.x + hat_trans * std::cos(prev_particle.theta + hat_rot1);
  next.y = prev_particle.y + hat_trans * std::sin(prev_particle.theta + hat_rot1);
  next.theta = wrapAngle(prev_particle.theta + hat_rot1 + hat_rot2);
  return next;
}

MotionModelSamplerNode::MotionModelSamplerNode(const rclcpp::NodeOptions & options)
: Node("motion_model_sampler", options),
  rng_(42u)
{
  num_particles_ = declare_parameter<int>("num_particles", 300);
  alphas_.alpha1 = declare_parameter<double>("alpha1", 0.10);
  alphas_.alpha2 = declare_parameter<double>("alpha2", 0.10);
  alphas_.alpha3 = declare_parameter<double>("alpha3", 0.15);
  alphas_.alpha4 = declare_parameter<double>("alpha4", 0.10);

  particles_.assign(static_cast<size_t>(num_particles_), Pose2D{0.0, 0.0, 0.0});

  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "/odometry/filtered",
    rclcpp::QoS(10),
    std::bind(&MotionModelSamplerNode::odomCallback, this, std::placeholders::_1));

  particles_pub_ = create_publisher<geometry_msgs::msg::PoseArray>(
    "/izci/motion_particles",
    rclcpp::QoS(10));
}

void MotionModelSamplerNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  tf2::Quaternion q(
    msg->pose.pose.orientation.x,
    msg->pose.pose.orientation.y,
    msg->pose.pose.orientation.z,
    msg->pose.pose.orientation.w);
  double roll = 0.0, pitch = 0.0, yaw = 0.0;
  tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

  const Pose2D curr_odom{msg->pose.pose.position.x, msg->pose.pose.position.y, yaw};

  if (!has_prev_odom_) {
    prev_odom_ = curr_odom;
    particles_.assign(static_cast<size_t>(num_particles_), curr_odom);
    has_prev_odom_ = true;
    return;
  }

  for (auto & p : particles_) {
    p = sampleOdometryMotionModel(p, prev_odom_, curr_odom, alphas_, rng_);
  }
  prev_odom_ = curr_odom;

  geometry_msgs::msg::PoseArray array;
  array.header.stamp = msg->header.stamp;
  array.header.frame_id = msg->header.frame_id.empty() ? "odom" : msg->header.frame_id;
  array.poses.reserve(particles_.size());

  for (const auto & p : particles_) {
    geometry_msgs::msg::Pose pose_msg;
    pose_msg.position.x = p.x;
    pose_msg.position.y = p.y;
    tf2::Quaternion pq;
    pq.setRPY(0.0, 0.0, p.theta);
    pose_msg.orientation.x = pq.x();
    pose_msg.orientation.y = pq.y();
    pose_msg.orientation.z = pq.z();
    pose_msg.orientation.w = pq.w();
    array.poses.push_back(pose_msg);
  }

  particles_pub_->publish(array);
}

}  // namespace izci_localization
