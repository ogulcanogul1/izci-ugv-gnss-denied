#ifndef IZCI_CONTROLLER__NOISY_ODOMETRY_NODE_HPP_
#define IZCI_CONTROLLER__NOISY_ODOMETRY_NODE_HPP_

#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <random>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/transform_broadcaster.h>

namespace izci_controller
{

class NoisyOdometryNode : public rclcpp::Node
{
public:
  explicit NoisyOdometryNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  // /joint_states artımlarına sistematik sapma + Gaussian patinaj gürültüsü ekleyip /izci/odom_noisy yayınlar
  void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg);

  // Temel İZCİ sabitleri
  double wheel_radius_;
  double wheel_separation_;

  // Sistematik kalibrasyon / lastik basıncı hataları
  double wheel_radius_error_right_;
  double wheel_radius_error_left_;
  double wheel_separation_error_;

  // Stokastik arazi kayması (adım artımı radyan gürültüsü standart sapması)
  double slip_noise_std_;
  bool publish_tf_;

  // Tekrarlanabilir Gaussian üreteç (unit test ve saha benchmark için seed'li)
  std::mt19937 rng_;
  std::normal_distribution<double> slip_dist_;

  // Odometri durumu
  double x_{0.0};
  double y_{0.0};
  double theta_{0.0};
  double prev_right_pos_{0.0};
  double prev_left_pos_{0.0};
  rclcpp::Time prev_stamp_;
  bool has_prev_joint_state_{false};

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_noisy_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

}  // namespace izci_controller

#endif  // IZCI_CONTROLLER__NOISY_ODOMETRY_NODE_HPP_
