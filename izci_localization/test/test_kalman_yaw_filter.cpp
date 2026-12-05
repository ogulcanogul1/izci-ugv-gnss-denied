#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <optional>
#include <thread>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float64.hpp>

#include "izci_localization/kalman_yaw_filter.hpp"

using namespace std::chrono_literals;

namespace
{

class KalmanYawFilterTest : public ::testing::Test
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

  struct Harness
  {
    std::shared_ptr<izci_localization::KalmanYawFilter> filter;
    std::shared_ptr<rclcpp::Node> tester;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr out_sub;
    rclcpp::executors::SingleThreadedExecutor executor;
    std::optional<double> last_out;

    explicit Harness(const rclcpp::NodeOptions & opts = rclcpp::NodeOptions())
    {
      filter = std::make_shared<izci_localization::KalmanYawFilter>(opts);
      tester = std::make_shared<rclcpp::Node>("kalman_yaw_filter_tester");

      odom_pub = tester->create_publisher<nav_msgs::msg::Odometry>("/izci/odom_noisy", 10);
      imu_pub = tester->create_publisher<sensor_msgs::msg::Imu>("/imu/out", 10);
      out_sub = tester->create_subscription<std_msgs::msg::Float64>(
        "/izci/yaw_rate_filtered",
        10,
        [this](const std_msgs::msg::Float64::SharedPtr msg) { last_out = msg->data; });

      executor.add_node(filter);
      executor.add_node(tester);

      const auto deadline = std::chrono::steady_clock::now() + 2s;
      while (std::chrono::steady_clock::now() < deadline &&
        (odom_pub->get_subscription_count() == 0 ||
        imu_pub->get_subscription_count() == 0 ||
        out_sub->get_publisher_count() == 0))
      {
        executor.spin_some(10ms);
        std::this_thread::sleep_for(5ms);
      }
    }

    ~Harness()
    {
      executor.remove_node(filter);
      executor.remove_node(tester);
    }

    double sendImuAndReceive(double yaw_rate)
    {
      executor.spin_some(5ms);
      last_out.reset();
      sensor_msgs::msg::Imu msg;
      msg.angular_velocity.z = yaw_rate;
      imu_pub->publish(msg);

      const auto deadline = std::chrono::steady_clock::now() + 2s;
      while (std::chrono::steady_clock::now() < deadline && !last_out.has_value()) {
        executor.spin_some(10ms);
        std::this_thread::sleep_for(5ms);
      }
      EXPECT_TRUE(last_out.has_value());
      return last_out.value_or(0.0);
    }
  };
};

// 1) Büyük başlangıç varyansı (P0=100) ile filtre ilk IMU ölçümüne hızla yakınsamalı
TEST_F(KalmanYawFilterTest, ConvergesQuicklyWithLargeInitialVariance)
{
  Harness h;
  const double out = h.sendImuAndReceive(1.0);
  // K = 100 / (100 + 0.01) = 0.9999 -> out ≈ 0.9999 rad/s
  EXPECT_NEAR(out, 1.0, 1e-3);
  EXPECT_LT(h.filter->variance(), 0.02);
}

// 2) Ölçüm varyansı R büyütüldüğünde Kalman kazancı K küçülür ve gürültüyü daha çok süzer
TEST_F(KalmanYawFilterTest, HigherMeasurementVarianceSmoothsMore)
{
  rclcpp::NodeOptions opts_low_r;
  opts_low_r.parameter_overrides({
    rclcpp::Parameter("initial_mean", 0.0),
    rclcpp::Parameter("initial_variance", 0.04),
    rclcpp::Parameter("measurement_variance", 0.01),
  });
  Harness h_low_r(opts_low_r);
  const double out_low_r = h_low_r.sendImuAndReceive(1.0);
  // K = 0.04 / (0.04 + 0.01) = 0.80
  EXPECT_NEAR(h_low_r.filter->lastKalmanGain(), 0.80, 1e-6);
  EXPECT_NEAR(out_low_r, 0.80, 1e-6);

  rclcpp::NodeOptions opts_high_r;
  opts_high_r.parameter_overrides({
    rclcpp::Parameter("initial_mean", 0.0),
    rclcpp::Parameter("initial_variance", 0.04),
    rclcpp::Parameter("measurement_variance", 0.36),
  });
  Harness h_high_r(opts_high_r);
  const double out_high_r = h_high_r.sendImuAndReceive(1.0);
  // K = 0.04 / (0.04 + 0.36) = 0.10 -> gürültülü ölçüm sıçramasını %90 süzer!
  EXPECT_NEAR(h_high_r.filter->lastKalmanGain(), 0.10, 1e-6);
  EXPECT_NEAR(out_high_r, 0.10, 1e-6);
  EXPECT_LT(out_high_r, out_low_r);
}

// 3) Boz & Gözlemle (Sağır Filtre Hatası): P0 = 0.0 ve Q = 0.0 iken K = 0 kilitlenir
TEST_F(KalmanYawFilterTest, ZeroInitialVarianceCausesDeafFilter)
{
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({
    rclcpp::Parameter("initial_mean", 0.0),
    rclcpp::Parameter("initial_variance", 0.0),
    rclcpp::Parameter("motion_variance", 0.0),
    rclcpp::Parameter("measurement_variance", 0.01),
  });
  Harness h(opts);

  const double out = h.sendImuAndReceive(2.5);
  EXPECT_DOUBLE_EQ(h.filter->lastKalmanGain(), 0.0);
  EXPECT_DOUBLE_EQ(out, 0.0);  // Ölçümü tamamen yok saydı!
}

}  // namespace
