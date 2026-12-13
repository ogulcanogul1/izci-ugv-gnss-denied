#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <vector>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "izci_controller/differential_controller.hpp"

using namespace std::chrono_literals;

namespace
{

// İZCİ fiziksel referans sabitleri
constexpr double kTrueWheelRadius = 0.080;      // m
constexpr double kTrueWheelSeparation = 0.390;  // m
constexpr double kMaxWheelSpeed = 25.0;         // rad/s
constexpr double kTol = 1e-6;

class DifferentialControllerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  void SetUp() override
  {
    controller_ = std::make_shared<izci_controller::DifferentialController>();
    tester_ = std::make_shared<rclcpp::Node>("differential_controller_tester");

    cmd_pub_ = tester_->create_publisher<geometry_msgs::msg::TwistStamped>(
      "/izci/cmd_vel", rclcpp::QoS(10));

    wheel_sub_ = tester_->create_subscription<std_msgs::msg::Float64MultiArray>(
      "/simple_velocity_controller/commands",
      rclcpp::QoS(10),
      [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
        last_wheel_cmd_ = msg->data;
      });

    joint_pub_ = tester_->create_publisher<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::QoS(10));

    odom_sub_ = tester_->create_subscription<nav_msgs::msg::Odometry>(
      "/izci/odom_raw",
      rclcpp::QoS(10),
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        last_odom_ = *msg;
      });

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(tester_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, tester_, false);

    executor_.add_node(controller_);
    executor_.add_node(tester_);

    // DDS eşleşmesi (discovery) tamamlanana kadar bekle
    const auto discovery_deadline = std::chrono::steady_clock::now() + 2s;
    while (std::chrono::steady_clock::now() < discovery_deadline &&
      (cmd_pub_->get_subscription_count() == 0 ||
      wheel_sub_->get_publisher_count() == 0 ||
      joint_pub_->get_subscription_count() == 0 ||
      odom_sub_->get_publisher_count() == 0))
    {
      executor_.spin_some(10ms);
      std::this_thread::sleep_for(5ms);
    }
  }

  void TearDown() override
  {
    executor_.remove_node(controller_);
    executor_.remove_node(tester_);
    tf_listener_.reset();
    tf_buffer_.reset();
    controller_.reset();
    tester_.reset();
  }

  // /joint_states yayınlar (ters sırada: [wheel_left_joint, wheel_right_joint])
  void publishJointState(double stamp_sec, double right_rad, double left_rad, bool expect_odom)
  {
    if (expect_odom) {
      executor_.spin_some(5ms);
      last_odom_.reset();
    }

    sensor_msgs::msg::JointState js;
    const int64_t ns = static_cast<int64_t>(std::llround(stamp_sec * 1e9));
    js.header.stamp.sec = static_cast<int32_t>(ns / 1000000000LL);
    js.header.stamp.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
    // Kasıtlı olarak Gazebo/ros2_control gibi alfabetik (sol önce, sağ sonra) sırada gönder!
    js.name = {"wheel_left_joint", "wheel_right_joint"};
    js.position = {left_rad, right_rad};

    joint_pub_->publish(js);

    if (expect_odom) {
      const auto deadline = std::chrono::steady_clock::now() + 2s;
      while (std::chrono::steady_clock::now() < deadline && !last_odom_.has_value()) {
        executor_.spin_some(10ms);
        std::this_thread::sleep_for(5ms);
      }
      EXPECT_TRUE(last_odom_.has_value()) << "/izci/odom_raw mesaji gelmedi!";
    } else {
      for (int i = 0; i < 5; ++i) {
        executor_.spin_some(10ms);
        std::this_thread::sleep_for(5ms);
      }
    }
  }

  // /izci/cmd_vel yayınlayıp kontrolcünün ürettiği [sağ, sol] rad/s cevabını bekler
  std::vector<double> sendVelocityAndReceive(double linear_x, double angular_z)
  {
    // Önceki test adımından kuyrukta kalan olası mesajları temizle
    executor_.spin_some(5ms);
    last_wheel_cmd_.reset();

    geometry_msgs::msg::TwistStamped msg;
    msg.header.stamp = tester_->now();
    msg.twist.linear.x = linear_x;
    msg.twist.angular.z = angular_z;

    // Tek mesaj yayınla ve karşılık gelen tek cevabı bekle
    cmd_pub_->publish(msg);

    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (std::chrono::steady_clock::now() < deadline && !last_wheel_cmd_.has_value()) {
      executor_.spin_some(10ms);
      std::this_thread::sleep_for(5ms);
    }

    EXPECT_TRUE(last_wheel_cmd_.has_value()) << "Kontrolcuden tekerlek komutu gelmedi!";
    return last_wheel_cmd_.value_or(std::vector<double>{});
  }

  std::shared_ptr<izci_controller::DifferentialController> controller_;
  std::shared_ptr<rclcpp::Node> tester_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr wheel_sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::optional<std::vector<double>> last_wheel_cmd_;
  std::optional<nav_msgs::msg::Odometry> last_odom_;
};

// 1) Düz ileri sürüş: v = 0.8 m/s, w = 0.0 rad/s -> [10.0, 10.0] rad/s
TEST_F(DifferentialControllerTest, StraightForwardKinematics)
{
  const auto cmd = sendVelocityAndReceive(0.8, 0.0);
  ASSERT_EQ(cmd.size(), 2u);
  EXPECT_NEAR(cmd[0], 10.0, kTol);  // sağ tekerlek
  EXPECT_NEAR(cmd[1], 10.0, kTol);  // sol tekerlek
}

// 2) Kavisli sola dönüş: v = 0.8 m/s, w = 0.5 rad/s -> [11.21875, 8.78125] rad/s
//    + İleri kinematik (M_s * M_s^-1 = I) sağlaması
TEST_F(DifferentialControllerTest, CurvedTurnAndForwardKinematicsConsistency)
{
  const double v_cmd = 0.8;
  const double w_cmd = 0.5;
  const auto cmd = sendVelocityAndReceive(v_cmd, w_cmd);
  ASSERT_EQ(cmd.size(), 2u);

  EXPECT_NEAR(cmd[0], 11.21875, kTol);
  EXPECT_NEAR(cmd[1], 8.78125, kTol);

  // İleri kinematikle geri dönüş sağlaması
  const double v_recovered = (kTrueWheelRadius / 2.0) * (cmd[0] + cmd[1]);
  const double w_recovered = (kTrueWheelRadius / kTrueWheelSeparation) * (cmd[0] - cmd[1]);
  EXPECT_NEAR(v_recovered, v_cmd, kTol);
  EXPECT_NEAR(w_recovered, w_cmd, kTol);
}

// 3) Güvenlik doyumu (clamping): aşırı hız komutu +-25.0 rad/s ile sınırlandırılmalı
TEST_F(DifferentialControllerTest, ClampsExcessiveWheelSpeed)
{
  const auto cmd_pos = sendVelocityAndReceive(5.0, 0.0);
  ASSERT_EQ(cmd_pos.size(), 2u);
  EXPECT_DOUBLE_EQ(cmd_pos[0], kMaxWheelSpeed);
  EXPECT_DOUBLE_EQ(cmd_pos[1], kMaxWheelSpeed);

  const auto cmd_neg = sendVelocityAndReceive(-5.0, 0.0);
  ASSERT_EQ(cmd_neg.size(), 2u);
  EXPECT_DOUBLE_EQ(cmd_neg[0], -kMaxWheelSpeed);
  EXPECT_DOUBLE_EQ(cmd_neg[1], -kMaxWheelSpeed);
}

// 4) Dinamik parametre doğrulama: sıfır veya negatif r / L reddedilmeli
TEST_F(DifferentialControllerTest, RejectsNonPositiveParameters)
{
  const auto res_neg_r = controller_->set_parameter(rclcpp::Parameter("wheel_radius", -0.05));
  EXPECT_FALSE(res_neg_r.successful);

  const auto res_zero_l = controller_->set_parameter(rclcpp::Parameter("wheel_separation", 0.0));
  EXPECT_FALSE(res_zero_l.successful);

  // Eski geçerli değerlerin bozulmadığını doğrula
  EXPECT_DOUBLE_EQ(controller_->get_parameter("wheel_radius").as_double(), kTrueWheelRadius);
  EXPECT_DOUBLE_EQ(controller_->get_parameter("wheel_separation").as_double(), kTrueWheelSeparation);
}

// 5) Adım 4.2 Kalibrasyon Deneyi: wheel_separation +%10 yanlış girilirse %10 fazla dönüş (99 deg)
TEST_F(DifferentialControllerTest, WrongWheelSeparationCausesTenPercentTurnOvershoot)
{
  // Doğru kalibrasyonla (L = 0.390 m) w = 1.0 rad/s
  const auto cmd_calibrated = sendVelocityAndReceive(0.0, 1.0);
  ASSERT_EQ(cmd_calibrated.size(), 2u);
  const double w_actual_calibrated =
    (kTrueWheelRadius / kTrueWheelSeparation) * (cmd_calibrated[0] - cmd_calibrated[1]);
  EXPECT_NEAR(w_actual_calibrated, 1.0, kTol);

  // +%10 kalibrasyon hatası: L_wrong = 0.429 m
  const double wrong_separation = kTrueWheelSeparation * 1.10;
  const auto res = controller_->set_parameter(
    rclcpp::Parameter("wheel_separation", wrong_separation));
  ASSERT_TRUE(res.successful);

  const auto cmd_miscalibrated = sendVelocityAndReceive(0.0, 1.0);
  ASSERT_EQ(cmd_miscalibrated.size(), 2u);

  // Fiziksel araç hâlâ L = 0.390 m olduğu için gerçek açısal hız 1.10 rad/s olur!
  const double w_actual_miscalibrated =
    (kTrueWheelRadius / kTrueWheelSeparation) * (cmd_miscalibrated[0] - cmd_miscalibrated[1]);
  EXPECT_NEAR(w_actual_miscalibrated, 1.10, kTol);

  // 90 derece (pi/2 s) dönüş komutunda gerçek dönüş açısı 99 derece olur
  const double commanded_deg = 90.0;
  const double actual_deg = commanded_deg * (w_actual_miscalibrated / 1.0);
  EXPECT_NEAR(actual_deg, 99.0, 1e-4);
}

// 6) Adım 5.1: Düz 1.0 m ilerleme + ters sıralı /joint_states + dinamik TF2 yayını
TEST_F(DifferentialControllerTest, WheelOdometryStraightLineAndDynamicTF)
{
  // t = 1.0 s (ilk mesaj: referans kaydet, odom yayınlanmaz)
  publishJointState(1.0, 0.0, 0.0, false);

  // t = 2.0 s: her iki tekerlek 12.5 rad (12.5 * 0.080 = 1.0 m düz ileri)
  publishJointState(2.0, 12.5, 12.5, true);
  ASSERT_TRUE(last_odom_.has_value());

  EXPECT_EQ(last_odom_->header.frame_id, "odom");
  EXPECT_EQ(last_odom_->child_frame_id, "base_footprint");
  EXPECT_NEAR(last_odom_->pose.pose.position.x, 1.0, kTol);
  EXPECT_NEAR(last_odom_->pose.pose.position.y, 0.0, kTol);
  EXPECT_NEAR(last_odom_->twist.twist.linear.x, 1.0, kTol);
  EXPECT_NEAR(last_odom_->twist.twist.angular.z, 0.0, kTol);

  // Birim quaternion normu kontrolü
  const auto & q = last_odom_->pose.pose.orientation;
  const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  EXPECT_NEAR(norm, 1.0, kTol);

  // Dinamik odom -> base_footprint TF2 dönüşümünün yayınlandığını doğrula
  bool tf_found = false;
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (std::chrono::steady_clock::now() < deadline && !tf_found) {
    executor_.spin_some(10ms);
    if (tf_buffer_->canTransform("odom", "base_footprint", tf2::TimePointZero)) {
      const auto tf_msg = tf_buffer_->lookupTransform("odom", "base_footprint", tf2::TimePointZero);
      EXPECT_NEAR(tf_msg.transform.translation.x, 1.0, kTol);
      EXPECT_NEAR(tf_msg.transform.translation.y, 0.0, kTol);
      tf_found = true;
    }
    std::this_thread::sleep_for(5ms);
  }
  EXPECT_TRUE(tf_found) << "odom -> base_footprint TF2 donusumu alinamadi!";
}

// 7) Adım 5.1 Boz & Gözlemle: 90 derecelik çember yayında Orta Nokta (RK2) vs. Euler doğruluğu
TEST_F(DifferentialControllerTest, MidpointIntegrationBeatsEulerOnCurvedArc)
{
  // R = 1.0 m yarıçaplı çeyrek çember (90 deg sola): gerçek bitiş noktası (x = 1.0, y = 1.0, theta = pi/2)
  const double R = 1.0;
  const int steps = 10;
  const double total_theta = M_PI / 2.0;
  const double dtheta_step = total_theta / steps;
  const double ds_step = R * dtheta_step;

  // Her adımda sağ ve sol tekerlek açı artışı
  const double d_right_rad = (ds_step + (kTrueWheelSeparation / 2.0) * dtheta_step) / kTrueWheelRadius;
  const double d_left_rad = (ds_step - (kTrueWheelSeparation / 2.0) * dtheta_step) / kTrueWheelRadius;

  // Karşılaştırma için basit Euler entegrasyonunu da paralel hesapla
  double euler_x = 0.0;
  double euler_y = 0.0;
  double euler_theta = 0.0;

  double right_acc = 0.0;
  double left_acc = 0.0;
  publishJointState(1.0, 0.0, 0.0, false);

  for (int i = 1; i <= steps; ++i) {
    right_acc += d_right_rad;
    left_acc += d_left_rad;
    publishJointState(1.0 + 0.1 * i, right_acc, left_acc, true);

    euler_x += ds_step * std::cos(euler_theta);
    euler_y += ds_step * std::sin(euler_theta);
    euler_theta += dtheta_step;
  }

  ASSERT_TRUE(last_odom_.has_value());
  const double rk2_err = std::hypot(
    last_odom_->pose.pose.position.x - R,
    last_odom_->pose.pose.position.y - R);
  const double euler_err = std::hypot(euler_x - R, euler_y - R);

  // RK2 hatası ~0.0015 m iken Euler hatası ~0.11 m'dir (RK2 ~70 kat daha hassas!)
  EXPECT_LT(rk2_err, 0.005);
  EXPECT_GT(euler_err, 0.05);
  EXPECT_LT(rk2_err * 10.0, euler_err);

  // Quaternion -> Yaw dönüşümünün tam +pi/2 olduğunu doğrula
  const auto & q_msg = last_odom_->pose.pose.orientation;
  tf2::Quaternion q(q_msg.x, q_msg.y, q_msg.z, q_msg.w);
  double roll, pitch, yaw;
  tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
  EXPECT_NEAR(yaw, M_PI / 2.0, 1e-5);
}

TEST_F(DifferentialControllerTest, WatchdogZerosWheelsOnCommandTimeout)
{
  // İleri hız komutu gönderildiğinde tekerleklerin dönmeye başladığını doğrula
  const auto initial_cmd = sendVelocityAndReceive(0.8, 0.0);
  ASSERT_EQ(initial_cmd.size(), 2u);
  EXPECT_NEAR(initial_cmd[0], 10.0, kTol);
  EXPECT_NEAR(initial_cmd[1], 10.0, kTol);

  // Komut akışı kesildiğinde 0.5 s timeout sonrası watchdog {0.0, 0.0} yayınlamalıdır
  last_wheel_cmd_.reset();
  const auto deadline = std::chrono::steady_clock::now() + 1500ms;
  while (std::chrono::steady_clock::now() < deadline && !last_wheel_cmd_.has_value()) {
    executor_.spin_some(20ms);
    std::this_thread::sleep_for(10ms);
  }

  ASSERT_TRUE(last_wheel_cmd_.has_value()) << "Watchdog zaman asiminda sifirlama yayinlamadi!";
  ASSERT_EQ(last_wheel_cmd_->size(), 2u);
  EXPECT_NEAR((*last_wheel_cmd_)[0], 0.0, kTol);
  EXPECT_NEAR((*last_wheel_cmd_)[1], 0.0, kTol);
}

}  // namespace
