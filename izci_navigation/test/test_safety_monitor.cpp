#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <vector>

#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>

#include "izci_navigation/safety_monitor_node.hpp"

using izci_navigation::evaluateLaserSafety;
using izci_navigation::SafetyEvalResult;
using izci_navigation::SafetyMonitorNode;
using izci_navigation::SafetyState;

TEST(SafetyMonitorCoreTest, HandlesNanAndInfGracefully)
{
  const std::vector<float> ranges = {
    std::numeric_limits<float>::quiet_NaN(),
    std::numeric_limits<float>::infinity(),
    -std::numeric_limits<float>::infinity(),
    0.05F,
    15.0F
  };

  const SafetyEvalResult res = evaluateLaserSafety(
    ranges, -M_PI, 0.1F, 0.12F, 12.0F, 0.100, 0.0, 0.45, 0.90, 0.35);

  EXPECT_EQ(res.state, SafetyState::FREE);
  EXPECT_TRUE(std::isinf(res.min_distance_m));
}

TEST(SafetyMonitorCoreTest, DetectsDangerWithLidarOffset)
{
  // Tek ışın tam arkada (theta = pi): lidar_link'e göre 0.50 m -> base_footprint'te -0.40 m
  const std::vector<float> ranges = {0.50F};
  const SafetyEvalResult res = evaluateLaserSafety(
    ranges, static_cast<float>(M_PI), 0.01745F, 0.12F, 12.0F, 0.100, 0.0, 0.45, 0.90, 0.35);

  EXPECT_NEAR(res.closest_x_base, -0.40, 1e-4);
  EXPECT_NEAR(res.min_distance_m, 0.40, 1e-4);
  EXPECT_EQ(res.state, SafetyState::DANGER);
}

TEST(SafetyMonitorCoreTest, SpeedScalingExpandsDangerZone)
{
  // Tam önde (theta = 0): r = 0.55 m -> x_base = 0.65 m
  const std::vector<float> ranges = {0.55F};

  // Dururken (vx = 0.0): d_danger = 0.45, d_warn = 0.90 -> WARNING
  const SafetyEvalResult stationary = evaluateLaserSafety(
    ranges, 0.0F, 0.01745F, 0.12F, 12.0F, 0.100, 0.0, 0.45, 0.90, 0.35);
  EXPECT_EQ(stationary.state, SafetyState::WARNING);

  // Tam ileri hızda (vx = 1.0): d_danger = 0.45 + 0.35 * 1.0 = 0.80 m -> DANGER
  const SafetyEvalResult moving = evaluateLaserSafety(
    ranges, 0.0F, 0.01745F, 0.12F, 12.0F, 0.100, 1.0, 0.45, 0.90, 0.35);
  EXPECT_NEAR(moving.effective_danger_radius_m, 0.80, 1e-6);
  EXPECT_EQ(moving.state, SafetyState::DANGER);
}

TEST(SafetyMonitorLifecycleTest, LifecycleTransitions)
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }

  auto node = std::make_shared<SafetyMonitorNode>();
  EXPECT_EQ(
    node->get_current_state().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);

  EXPECT_EQ(
    node->configure().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  EXPECT_EQ(
    node->activate().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  EXPECT_EQ(
    node->deactivate().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  EXPECT_EQ(
    node->cleanup().id(),
    lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);

  node.reset();
  rclcpp::shutdown();
}
