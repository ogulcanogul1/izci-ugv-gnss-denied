#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <vector>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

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

    executor_.add_node(controller_);
    executor_.add_node(tester_);

    // DDS eşleşmesi (discovery) tamamlanana kadar bekle
    const auto discovery_deadline = std::chrono::steady_clock::now() + 2s;
    while (std::chrono::steady_clock::now() < discovery_deadline &&
      (cmd_pub_->get_subscription_count() == 0 || wheel_sub_->get_publisher_count() == 0))
    {
      executor_.spin_some(10ms);
      std::this_thread::sleep_for(5ms);
    }
  }

  void TearDown() override
  {
    executor_.remove_node(controller_);
    executor_.remove_node(tester_);
    controller_.reset();
    tester_.reset();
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
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::optional<std::vector<double>> last_wheel_cmd_;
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

}  // namespace
