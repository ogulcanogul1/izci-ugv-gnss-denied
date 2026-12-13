#include "izci_controller/differential_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <stdexcept>
#include <tf2/LinearMath/Quaternion.h>

namespace izci_controller
{

DifferentialController::DifferentialController(const rclcpp::NodeOptions & options)
: Node("differential_controller", options)
{
  // İZCİ fiziksel sabitleri ve TF yayın anahtarı (Faz 6 EKF için kapatılabilir)
  wheel_radius_ = declare_parameter<double>("wheel_radius", 0.080);
  wheel_separation_ = declare_parameter<double>("wheel_separation", 0.390);
  max_wheel_speed_ = declare_parameter<double>("max_wheel_speed", 25.0);
  cmd_vel_timeout_sec_ = declare_parameter<double>("cmd_vel_timeout_sec", 0.5);
  publish_tf_ = declare_parameter<bool>("publish_tf", true);

  if (wheel_radius_ <= 0.0 || wheel_separation_ <= 0.0 ||
    max_wheel_speed_ <= 0.0 || cmd_vel_timeout_sec_ <= 0.0)
  {
    throw std::invalid_argument(
            "wheel_radius, wheel_separation, max_wheel_speed ve cmd_vel_timeout_sec pozitif olmalidir!");
  }

  updateConversionMatrices();

  // Çalışma zamanı parametre doğrulama callback'i
  param_cb_handle_ = add_on_set_parameters_callback(
    std::bind(&DifferentialController::parametersCallback, this, std::placeholders::_1));

  // Üst katmandan gelen (v, omega) hız komutu aboneliği (ROS 2 Jazzy TwistStamped)
  vel_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
    "/izci/cmd_vel",
    rclcpp::QoS(10),
    std::bind(&DifferentialController::velocityCallback, this, std::placeholders::_1));

  // Encoder açılarını okumak için /joint_states aboneliği
  joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states",
    rclcpp::QoS(10),
    std::bind(&DifferentialController::jointStateCallback, this, std::placeholders::_1));

  // ros2_control simple_velocity_controller'a [sağ, sol] rad/s yayınlayıcı
  wheel_cmd_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
    "/simple_velocity_controller/commands",
    rclcpp::QoS(10));

  // Gürültüsüz referans tekerlek odometrisi yayıncısı
  odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(
    "/izci/odom_raw",
    rclcpp::QoS(10));

  // Dinamik odom -> base_footprint TF2 yayıncısı
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  // Watchdog zamanlayıcısı: 50 ms (20 Hz) periyotla komut zaman aşımını denetler
  last_cmd_time_ = now();
  watchdog_timer_ = create_wall_timer(
    std::chrono::milliseconds(50),
    std::bind(&DifferentialController::watchdogCallback, this));

  RCLCPP_INFO(
    get_logger(),
    "DifferentialController baslatildi (r=%.3f m, L=%.3f m, max_wheel_speed=%.1f rad/s, publish_tf=%s)",
    wheel_radius_, wheel_separation_, max_wheel_speed_, publish_tf_ ? "true" : "false");
}

void DifferentialController::updateConversionMatrices()
{
  // İleri kinematik matrisi M_s: [v; omega] = M_s * [phi_dot_R; phi_dot_L]
  speed_conversion_ <<
    wheel_radius_ / 2.0, wheel_radius_ / 2.0,
    wheel_radius_ / wheel_separation_, -wheel_radius_ / wheel_separation_;

  // Ters kinematik matrisi M_s^-1: [phi_dot_R; phi_dot_L] = M_s^-1 * [v; omega]
  speed_conversion_inv_ = speed_conversion_.inverse();
}

void DifferentialController::velocityCallback(
  const geometry_msgs::msg::TwistStamped::SharedPtr msg)
{
  // Gövde hız vektörü: [v (m/s); omega (rad/s)]
  Eigen::Vector2d robot_speed(msg->twist.linear.x, msg->twist.angular.z);

  // Ters kinematik çarpımı: [sağ_rad_s; sol_rad_s]
  Eigen::Vector2d wheel_speed = speed_conversion_inv_ * robot_speed;

  // Güvenlik sınırı (clamping): [-max_wheel_speed_, +max_wheel_speed_]
  const double right_cmd = std::clamp(wheel_speed.x(), -max_wheel_speed_, max_wheel_speed_);
  const double left_cmd = std::clamp(wheel_speed.y(), -max_wheel_speed_, max_wheel_speed_);

  std_msgs::msg::Float64MultiArray cmd_msg;
  cmd_msg.data = {right_cmd, left_cmd};
  wheel_cmd_pub_->publish(cmd_msg);

  last_cmd_time_ = now();
  has_active_cmd_ = (std::abs(right_cmd) > 1e-6 || std::abs(left_cmd) > 1e-6);
}

void DifferentialController::watchdogCallback()
{
  if (!has_active_cmd_) {
    return;
  }

  const double elapsed = (now() - last_cmd_time_).seconds();
  if (elapsed > cmd_vel_timeout_sec_) {
    std_msgs::msg::Float64MultiArray stop_msg;
    stop_msg.data = {0.0, 0.0};
    wheel_cmd_pub_->publish(stop_msg);
    has_active_cmd_ = false;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Watchdog: %.2f s boyunca /izci/cmd_vel gelmedi, tekerlekler durduruldu.", elapsed);
  }
}

void DifferentialController::jointStateCallback(
  const sensor_msgs::msg::JointState::SharedPtr msg)
{
  // 1) İsim tabanlı indeks eşleştirmesi (/joint_states sırası garanti değildir!)
  int right_idx = -1;
  int left_idx = -1;
  for (size_t i = 0; i < msg->name.size(); ++i) {
    if (msg->name[i] == "wheel_right_joint") {
      right_idx = static_cast<int>(i);
    } else if (msg->name[i] == "wheel_left_joint") {
      left_idx = static_cast<int>(i);
    }
  }

  if (right_idx < 0 || left_idx < 0 ||
    static_cast<size_t>(right_idx) >= msg->position.size() ||
    static_cast<size_t>(left_idx) >= msg->position.size())
  {
    return;
  }

  // 2) Zaman farkı (dt) mesajın kendi header.stamp damgasından hesaplanır
  const rclcpp::Time current_stamp(msg->header.stamp);
  const double right_pos = msg->position[static_cast<size_t>(right_idx)];
  const double left_pos = msg->position[static_cast<size_t>(left_idx)];

  if (!has_prev_joint_state_) {
    prev_right_pos_ = right_pos;
    prev_left_pos_ = left_pos;
    prev_stamp_ = current_stamp;
    has_prev_joint_state_ = true;
    return;
  }

  const double dt = (current_stamp - prev_stamp_).seconds();
  if (dt <= 0.0) {
    return;
  }

  // 3) Tekerlek açı farklarından doğrusal (ds) ve açısal (dtheta) yer değiştirme
  const double d_right = wheel_radius_ * (right_pos - prev_right_pos_);
  const double d_left = wheel_radius_ * (left_pos - prev_left_pos_);
  const double ds = (d_right + d_left) / 2.0;
  const double dtheta = (d_right - d_left) / wheel_separation_;

  prev_right_pos_ = right_pos;
  prev_left_pos_ = left_pos;
  prev_stamp_ = current_stamp;

  // 4) Orta Nokta (RK2) entegrasyonu ve [-pi, pi] açı normalizasyonu
  const double theta_mid = theta_ + dtheta / 2.0;
  x_ += ds * std::cos(theta_mid);
  y_ += ds * std::sin(theta_mid);
  theta_ = std::atan2(std::sin(theta_ + dtheta), std::cos(theta_ + dtheta));

  const double linear_vel = ds / dt;
  const double angular_vel = dtheta / dt;

  // 5) Yönelim açısını birim Quaternion'a çevir (ROS sırası: x, y, z, w)
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, theta_);
  q.normalize();

  // 6) nav_msgs/Odometry mesajını doldur ve /izci/odom_raw topiğine yayınla
  nav_msgs::msg::Odometry odom_msg;
  odom_msg.header.stamp = msg->header.stamp;
  odom_msg.header.frame_id = "odom";
  odom_msg.child_frame_id = "base_footprint";

  odom_msg.pose.pose.position.x = x_;
  odom_msg.pose.pose.position.y = y_;
  odom_msg.pose.pose.position.z = 0.0;
  odom_msg.pose.pose.orientation.x = q.x();
  odom_msg.pose.pose.orientation.y = q.y();
  odom_msg.pose.pose.orientation.z = q.z();
  odom_msg.pose.pose.orientation.w = q.w();

  odom_msg.twist.twist.linear.x = linear_vel;
  odom_msg.twist.twist.angular.z = angular_vel;

  odom_pub_->publish(odom_msg);

  // 7) Opsiyonel dinamik odom -> base_footprint TF2 yayını
  if (publish_tf_) {
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = msg->header.stamp;
    tf_msg.header.frame_id = "odom";
    tf_msg.child_frame_id = "base_footprint";
    tf_msg.transform.translation.x = x_;
    tf_msg.transform.translation.y = y_;
    tf_msg.transform.translation.z = 0.0;
    tf_msg.transform.rotation.x = q.x();
    tf_msg.transform.rotation.y = q.y();
    tf_msg.transform.rotation.z = q.z();
    tf_msg.transform.rotation.w = q.w();
    tf_broadcaster_->sendTransform(tf_msg);
  }
}

rcl_interfaces::msg::SetParametersResult DifferentialController::parametersCallback(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  double new_radius = wheel_radius_;
  double new_separation = wheel_separation_;
  double new_max_speed = max_wheel_speed_;
  double new_timeout = cmd_vel_timeout_sec_;
  bool new_publish_tf = publish_tf_;

  for (const auto & param : parameters) {
    if (param.get_name() == "wheel_radius") {
      if (param.as_double() <= 0.0) {
        result.successful = false;
        result.reason = "wheel_radius pozitif (0'dan buyuk) olmalidir!";
        return result;
      }
      new_radius = param.as_double();
    } else if (param.get_name() == "wheel_separation") {
      if (param.as_double() <= 0.0) {
        result.successful = false;
        result.reason = "wheel_separation pozitif (0'dan buyuk) olmalidir!";
        return result;
      }
      new_separation = param.as_double();
    } else if (param.get_name() == "max_wheel_speed") {
      if (param.as_double() <= 0.0) {
        result.successful = false;
        result.reason = "max_wheel_speed pozitif (0'dan buyuk) olmalidir!";
        return result;
      }
      new_max_speed = param.as_double();
    } else if (param.get_name() == "cmd_vel_timeout_sec") {
      if (param.as_double() <= 0.0) {
        result.successful = false;
        result.reason = "cmd_vel_timeout_sec pozitif (0'dan buyuk) olmalidir!";
        return result;
      }
      new_timeout = param.as_double();
    } else if (param.get_name() == "publish_tf") {
      new_publish_tf = param.as_bool();
    }
  }

  wheel_radius_ = new_radius;
  wheel_separation_ = new_separation;
  max_wheel_speed_ = new_max_speed;
  cmd_vel_timeout_sec_ = new_timeout;
  publish_tf_ = new_publish_tf;
  updateConversionMatrices();

  RCLCPP_INFO(
    get_logger(),
    "Kinematik matris guncellendi (r=%.3f m, L=%.3f m, max_wheel_speed=%.1f rad/s, publish_tf=%s)",
    wheel_radius_, wheel_separation_, max_wheel_speed_, publish_tf_ ? "true" : "false");

  return result;
}

}  // namespace izci_controller
