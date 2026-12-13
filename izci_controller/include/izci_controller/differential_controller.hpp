#ifndef IZCI_CONTROLLER__DIFFERENTIAL_CONTROLLER_HPP_
#define IZCI_CONTROLLER__DIFFERENTIAL_CONTROLLER_HPP_

#include <Eigen/Dense>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <vector>

namespace izci_controller
{

class DifferentialController : public rclcpp::Node
{
public:
  explicit DifferentialController(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  // wheel_radius ve wheel_separation'dan M_s ve M_s^-1 matrislerini hesaplar
  void updateConversionMatrices();

  // /izci/cmd_vel (TwistStamped) geldiğinde ters kinematikle [sağ, sol] rad/s yayınlar
  void velocityCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg);

  // Komut akışı cmd_vel_timeout_sec_ süresinden uzun kesilirse tekerlekleri sıfırlar
  void watchdogCallback();

  // /joint_states geldiğinde Orta Nokta (RK2) entegrasyonu ile /izci/odom_raw + TF yayınlar
  void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg);

  // Çalışma zamanı parametre değişikliklerini doğrular (<= 0 reddedilir)
  rcl_interfaces::msg::SetParametersResult parametersCallback(
    const std::vector<rclcpp::Parameter> & parameters);

  double wheel_radius_;
  double wheel_separation_;
  double max_wheel_speed_;
  double cmd_vel_timeout_sec_;
  bool publish_tf_;

  // M_s (ileri kinematik) ve M_s^-1 (ters kinematik)
  Eigen::Matrix2d speed_conversion_;
  Eigen::Matrix2d speed_conversion_inv_;

  // Watchdog zaman aşımı izleme durumu
  rclcpp::Time last_cmd_time_;
  bool has_active_cmd_{false};

  // Tekerlek odometrisi durum değişkenleri (odom frame'inde 2B pose)
  double x_{0.0};
  double y_{0.0};
  double theta_{0.0};
  double prev_right_pos_{0.0};
  double prev_left_pos_{0.0};
  rclcpp::Time prev_stamp_;
  bool has_prev_joint_state_{false};

  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr vel_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr wheel_cmd_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
};

}  // namespace izci_controller

#endif  // IZCI_CONTROLLER__DIFFERENTIAL_CONTROLLER_HPP_
