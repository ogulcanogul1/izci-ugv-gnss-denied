#include "izci_localization/kalman_yaw_filter.hpp"

#include <functional>

namespace izci_localization
{

KalmanYawFilter::KalmanYawFilter(const rclcpp::NodeOptions & options)
: Node("kalman_yaw_filter", options)
{
  // Başlangıç durumu: büyük P_0 ile filtre ilk ölçüme hızla yakınsar
  mean_ = declare_parameter<double>("initial_mean", 0.0);
  variance_ = declare_parameter<double>("initial_variance", 100.0);
  motion_variance_ = declare_parameter<double>("motion_variance", 0.04);
  measurement_variance_ = declare_parameter<double>("measurement_variance", 0.01);

  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "/izci/odom_noisy",
    rclcpp::QoS(10),
    std::bind(&KalmanYawFilter::odomCallback, this, std::placeholders::_1));

  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
    "/imu/out",
    rclcpp::QoS(10),
    std::bind(&KalmanYawFilter::imuCallback, this, std::placeholders::_1));

  filtered_pub_ = create_publisher<std_msgs::msg::Float64>(
    "/izci/yaw_rate_filtered",
    rclcpp::QoS(10));

  RCLCPP_INFO(
    get_logger(),
    "KalmanYawFilter baslatildi (P0=%.3f, Q=%.4f, R=%.4f)",
    variance_, motion_variance_, measurement_variance_);
}

void KalmanYawFilter::statePrediction(double motion)
{
  // İki Gaussian'ın toplamı: ortalama kayar, belirsizlik artar (P^- = P + Q)
  mean_ += motion;
  variance_ += motion_variance_;
}

void KalmanYawFilter::measurementUpdate(double measurement)
{
  // İki Gaussian'ın çarpımı: Kalman kazancı K = P^- / (P^- + R)
  const double denom = variance_ + measurement_variance_;
  if (denom <= 0.0) {
    last_kalman_gain_ = 0.0;
    return;
  }

  last_kalman_gain_ = variance_ / denom;
  mean_ = mean_ + last_kalman_gain_ * (measurement - mean_);
  variance_ = (1.0 - last_kalman_gain_) * variance_;
}

void KalmanYawFilter::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  const double current_yaw_rate = msg->twist.twist.angular.z;
  if (is_first_odom_) {
    last_odom_yaw_rate_ = current_yaw_rate;
    is_first_odom_ = false;
    return;
  }

  const double motion = current_yaw_rate - last_odom_yaw_rate_;
  last_odom_yaw_rate_ = current_yaw_rate;

  statePrediction(motion);
  publishFilteredYawRate();
}

void KalmanYawFilter::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  measurementUpdate(msg->angular_velocity.z);
  publishFilteredYawRate();
}

void KalmanYawFilter::publishFilteredYawRate()
{
  std_msgs::msg::Float64 out;
  out.data = mean_;
  filtered_pub_->publish(out);
}

}  // namespace izci_localization
