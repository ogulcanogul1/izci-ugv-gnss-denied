#ifndef IZCI_LOCALIZATION__KALMAN_YAW_FILTER_HPP_
#define IZCI_LOCALIZATION__KALMAN_YAW_FILTER_HPP_

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float64.hpp>

namespace izci_localization
{

class KalmanYawFilter : public rclcpp::Node
{
public:
  explicit KalmanYawFilter(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  // Birim testler ve gözlem için salt okunur durum erişimcileri
  double mean() const { return mean_; }
  double variance() const { return variance_; }
  double lastKalmanGain() const { return last_kalman_gain_; }

private:
  // /izci/odom_noisy geldiğinde State Prediction (Gaussian toplamı) çalıştırır
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);

  // /imu/out geldiğinde Measurement Update (Gaussian çarpımı) çalıştırır
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);

  void statePrediction(double motion);
  void measurementUpdate(double measurement);
  void publishFilteredYawRate();

  double mean_;                  // Tahmin edilen yaw hızı (rad/s)
  double variance_;              // Mevcut tahmin varyansı P
  double motion_variance_;       // Süreç/hareket gürültüsü varyansı Q
  double measurement_variance_;  // IMU ölçüm gürültüsü varyansı R
  double last_kalman_gain_{0.0};
  double last_odom_yaw_rate_{0.0};
  bool is_first_odom_{true};

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr filtered_pub_;
};

}  // namespace izci_localization

#endif  // IZCI_LOCALIZATION__KALMAN_YAW_FILTER_HPP_
