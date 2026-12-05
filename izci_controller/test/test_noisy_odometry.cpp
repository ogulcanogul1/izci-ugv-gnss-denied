#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <optional>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "izci_controller/noisy_odometry_node.hpp"

using namespace std::chrono_literals;

namespace
{

class NoisyOdometryTest : public ::testing::Test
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
    noisy_node_ = std::make_shared<izci_controller::NoisyOdometryNode>();
    tester_ = std::make_shared<rclcpp::Node>("noisy_odometry_tester");

    joint_pub_ = tester_->create_publisher<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::QoS(10));

    odom_sub_ = tester_->create_subscription<nav_msgs::msg::Odometry>(
      "/izci/odom_noisy",
      rclcpp::QoS(10),
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        last_odom_ = *msg;
      });

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(tester_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, tester_, false);

    executor_.add_node(noisy_node_);
    executor_.add_node(tester_);

    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (std::chrono::steady_clock::now() < deadline &&
      (joint_pub_->get_subscription_count() == 0 || odom_sub_->get_publisher_count() == 0))
    {
      executor_.spin_some(10ms);
      std::this_thread::sleep_for(5ms);
    }
  }

  void TearDown() override
  {
    executor_.remove_node(noisy_node_);
    executor_.remove_node(tester_);
    tf_listener_.reset();
    tf_buffer_.reset();
    noisy_node_.reset();
    tester_.reset();
  }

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
    js.name = {"wheel_left_joint", "wheel_right_joint"};
    js.position = {left_rad, right_rad};

    joint_pub_->publish(js);

    if (expect_odom) {
      const auto deadline = std::chrono::steady_clock::now() + 2s;
      while (std::chrono::steady_clock::now() < deadline && !last_odom_.has_value()) {
        executor_.spin_some(10ms);
        std::this_thread::sleep_for(5ms);
      }
      EXPECT_TRUE(last_odom_.has_value()) << "/izci/odom_noisy mesaji gelmedi!";
    } else {
      for (int i = 0; i < 5; ++i) {
        executor_.spin_some(10ms);
        std::this_thread::sleep_for(5ms);
      }
    }
  }

  std::shared_ptr<izci_controller::NoisyOdometryNode> noisy_node_;
  std::shared_ptr<rclcpp::Node> tester_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::optional<nav_msgs::msg::Odometry> last_odom_;
};

// 1) Araç duruyorken (d_phi = 0) patinaj gürültüsü eklenmemeli, konum tam (0, 0) kalmalı
TEST_F(NoisyOdometryTest, StationaryRobotHasZeroDrift)
{
  publishJointState(1.0, 0.0, 0.0, false);
  for (int i = 1; i <= 10; ++i) {
    publishJointState(1.0 + 0.1 * i, 0.0, 0.0, true);
  }
  ASSERT_TRUE(last_odom_.has_value());
  EXPECT_DOUBLE_EQ(last_odom_->pose.pose.position.x, 0.0);
  EXPECT_DOUBLE_EQ(last_odom_->pose.pose.position.y, 0.0);
  EXPECT_DOUBLE_EQ(last_odom_->twist.twist.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(last_odom_->twist.twist.angular.z, 0.0);
}

// 2) 6x6 Kovaryans Matrisi: ölçülen eksenlerde anlamlı sigma^2, ölçülmeyenlerde yüksek belirsizlik
TEST_F(NoisyOdometryTest, PublishesValidSixBySixCovariance)
{
  publishJointState(1.0, 0.0, 0.0, false);
  publishJointState(1.1, 1.0, 1.0, true);
  ASSERT_TRUE(last_odom_.has_value());

  const auto & p_cov = last_odom_->pose.covariance;
  const auto & t_cov = last_odom_->twist.covariance;

  // Ölçülen 2B pose köşegenleri pozitif ve küçük (varyans = sigma^2)
  EXPECT_GT(p_cov[0], 0.0);
  EXPECT_LT(p_cov[0], 1.0);
  EXPECT_GT(p_cov[7], 0.0);
  EXPECT_GT(p_cov[35], 0.0);

  // Ölçülmeyen z, roll, pitch eksenleri yüksek belirsizlikte (1e6)
  EXPECT_GE(p_cov[14], 1e5);
  EXPECT_GE(p_cov[21], 1e5);
  EXPECT_GE(p_cov[28], 1e5);

  // Hız kovaryansı (vx, vyaw) pozitif
  EXPECT_GT(t_cov[0], 0.0);
  EXPECT_GT(t_cov[35], 0.0);
}

// 3) 2 tam tur dönüşte gürültülü odometrinin yönelimi belirgin şekilde ayrışmalı ve TF yayınlanmalı
TEST_F(NoisyOdometryTest, TerrainSlipAndBiasCauseDivergenceAndNoisyTF)
{
  // Nominal L = 0.390, r = 0.080 ile 2 tam tur (4*pi rad) için gereken tekerlek açısı:
  // d_phi = (L / (2*r)) * (4*pi) = 2.4375 * 4*pi rad
  const double total_wheel_rad = 2.4375 * 4.0 * M_PI;
  const int steps = 40;
  const double step_rad = total_wheel_rad / steps;

  publishJointState(1.0, 0.0, 0.0, false);
  for (int i = 1; i <= steps; ++i) {
    publishJointState(1.0 + 0.05 * i, step_rad * i, -step_rad * i, true);
  }

  ASSERT_TRUE(last_odom_.has_value());
  EXPECT_EQ(last_odom_->header.frame_id, "odom");
  EXPECT_EQ(last_odom_->child_frame_id, "base_footprint_noisy");

  // Temiz odometri 2 tam tur sonunda tam yaw = 0.0 rad'a döner;
  // gürültülü + kalibrasyon hatalı odometri belirgin şekilde sapmalıdır (> 0.15 rad ~ 8.5 deg)
  const auto & q_msg = last_odom_->pose.pose.orientation;
  tf2::Quaternion q(q_msg.x, q_msg.y, q_msg.z, q_msg.w);
  double roll, pitch, yaw;
  tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
  EXPECT_GT(std::abs(yaw), 0.15);

  // Ayrı odom -> base_footprint_noisy TF dalı yayınlanıyor olmalı
  bool tf_found = false;
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (std::chrono::steady_clock::now() < deadline && !tf_found) {
    executor_.spin_some(10ms);
    if (tf_buffer_->canTransform("odom", "base_footprint_noisy", tf2::TimePointZero)) {
      tf_found = true;
    }
    std::this_thread::sleep_for(5ms);
  }
  EXPECT_TRUE(tf_found) << "odom -> base_footprint_noisy TF2 donusumu alinamadi!";
}

}  // namespace
