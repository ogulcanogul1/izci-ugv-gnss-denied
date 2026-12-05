#include "izci_controller/noisy_odometry_node.hpp"

#include <cmath>
#include <functional>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>

namespace izci_controller
{

NoisyOdometryNode::NoisyOdometryNode(const rclcpp::NodeOptions & options)
: Node("noisy_odometry_node", options),
  slip_dist_(0.0, 1.0)
{
  // Nominal İZCİ parametreleri
  wheel_radius_ = declare_parameter<double>("wheel_radius", 0.080);
  wheel_separation_ = declare_parameter<double>("wheel_separation", 0.390);

  // Sistematik hata: sağ/sol lastik yarıçap farkı ve iz genişliği kalibrasyon sapması
  wheel_radius_error_right_ = declare_parameter<double>("wheel_radius_error_right", 0.002);
  wheel_radius_error_left_ = declare_parameter<double>("wheel_radius_error_left", -0.001);
  wheel_separation_error_ = declare_parameter<double>("wheel_separation_error", 0.015);

  // Stokastik hata: her adımda açı artımına eklenen Gaussian kayma gürültüsü (rad)
  slip_noise_std_ = declare_parameter<double>("slip_noise_std", 0.015);
  const int64_t seed = declare_parameter<int64_t>("random_seed", 42);
  publish_tf_ = declare_parameter<bool>("publish_tf", true);

  rng_.seed(static_cast<std::mt19937::result_type>(seed));
  slip_dist_ = std::normal_distribution<double>(0.0, slip_noise_std_);

  joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states",
    rclcpp::QoS(10),
    std::bind(&NoisyOdometryNode::jointStateCallback, this, std::placeholders::_1));

  odom_noisy_pub_ = create_publisher<nav_msgs::msg::Odometry>(
    "/izci/odom_noisy",
    rclcpp::QoS(10));

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  RCLCPP_INFO(
    get_logger(),
    "NoisyOdometryNode baslatildi (slip_std=%.4f rad, dr_R=%.4f, dr_L=%.4f, dL=%.4f)",
    slip_noise_std_, wheel_radius_error_right_, wheel_radius_error_left_, wheel_separation_error_);
}

void NoisyOdometryNode::jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  // 1) İsim tabanlı indeks eşleştirmesi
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

  // 2) Mesaj zaman damgasından dt hesabı + ilk mesaj / dt <= 0 koruması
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

  // 3) Ham açı artımları
  double d_phi_right = right_pos - prev_right_pos_;
  double d_phi_left = left_pos - prev_left_pos_;

  prev_right_pos_ = right_pos;
  prev_left_pos_ = left_pos;
  prev_stamp_ = current_stamp;

  // 4) Kritik kural: Gürültü mutlak açıya değil ARTIMA eklenir (teleskopik iptal olmasın!)
  //    Ayrıca araç duruyorken (|d_phi| <= 1e-6) patinaj gürültüsü eklenmez.
  if (std::abs(d_phi_right) > 1e-6 && slip_noise_std_ > 0.0) {
    d_phi_right += slip_dist_(rng_);
  }
  if (std::abs(d_phi_left) > 1e-6 && slip_noise_std_ > 0.0) {
    d_phi_left += slip_dist_(rng_);
  }

  // 5) Sistematik kalibrasyon sapmalı yarıçap ve iz genişliği ile yer değiştirme hesabı
  const double r_right_eff = wheel_radius_ + wheel_radius_error_right_;
  const double r_left_eff = wheel_radius_ + wheel_radius_error_left_;
  const double sep_eff = wheel_separation_ + wheel_separation_error_;

  const double d_right = r_right_eff * d_phi_right;
  const double d_left = r_left_eff * d_phi_left;
  const double ds = (d_right + d_left) / 2.0;
  const double dtheta = (d_right - d_left) / sep_eff;

  // 6) Orta Nokta (RK2) entegrasyonu
  const double theta_mid = theta_ + dtheta / 2.0;
  x_ += ds * std::cos(theta_mid);
  y_ += ds * std::sin(theta_mid);
  theta_ = std::atan2(std::sin(theta_ + dtheta), std::cos(theta_ + dtheta));

  const double linear_vel = ds / dt;
  const double angular_vel = dtheta / dt;

  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, theta_);
  q.normalize();

  // 7) nav_msgs/Odometry + anlamlı 6x6 Kovaryans Matrisi (birimler: m^2, rad^2, (m/s)^2, (rad/s)^2)
  // Kritik kural: Twist hızları aracın gövde çerçevesinde (base_footprint) tanımlıdır;
  // child_frame_id = "base_footprint" olmalıdır ki robot_localization kendi TF'iyle pozitif geri besleme döngüsüne girmesin!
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

  // 6x6 satır-öncelikli kovaryans dizisi: [x, y, z, roll, pitch, yaw] -> köşegenler: 0, 7, 14, 21, 28, 35
  const double var_pos = 0.05 * 0.05;    // sigma_xy = 0.05 m -> 0.0025 m^2
  const double var_yaw = 0.08 * 0.08;    // sigma_yaw = 0.08 rad -> 0.0064 rad^2
  const double var_unmeasured = 1e6;     // 2B odometri z, roll, pitch ölçmez -> yüksek belirsizlik

  odom_msg.pose.covariance.fill(0.0);
  odom_msg.pose.covariance[0] = var_pos;         // x
  odom_msg.pose.covariance[7] = var_pos;         // y
  odom_msg.pose.covariance[14] = var_unmeasured; // z
  odom_msg.pose.covariance[21] = var_unmeasured; // roll
  odom_msg.pose.covariance[28] = var_unmeasured; // pitch
  odom_msg.pose.covariance[35] = var_yaw;        // yaw

  // Hız kovaryansı (Faz 6 EKF odom0 olarak vx ve vyaw kullanacak!)
  const double var_vx = 0.04 * 0.04;     // sigma_vx = 0.04 m/s -> 0.0016 (m/s)^2
  const double var_vyaw = 0.15 * 0.15;   // kaygan zeminde tekerlek yaw hızı belirsiz -> EKF IMU'ya daha çok güvensin!

  odom_msg.twist.covariance.fill(0.0);
  odom_msg.twist.covariance[0] = var_vx;          // vx
  odom_msg.twist.covariance[7] = var_unmeasured;  // vy
  odom_msg.twist.covariance[14] = var_unmeasured; // vz
  odom_msg.twist.covariance[21] = var_unmeasured; // vroll
  odom_msg.twist.covariance[28] = var_unmeasured; // vpitch
  odom_msg.twist.covariance[35] = var_vyaw;       // vyaw

  odom_noisy_pub_->publish(odom_msg);

  // 8) Ayrı karşılaştırma TF dalı: odom -> base_footprint_noisy (ana dal ile çakışmaz)
  if (publish_tf_) {
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = msg->header.stamp;
    tf_msg.header.frame_id = "odom";
    tf_msg.child_frame_id = "base_footprint_noisy";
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

}  // namespace izci_controller
