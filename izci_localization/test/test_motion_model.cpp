#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <vector>

#include "izci_localization/motion_model_sampler.hpp"

using izci_localization::computeMapToOdom;
using izci_localization::MotionAlphaParams;
using izci_localization::Pose2D;
using izci_localization::sampleOdometryMotionModel;
using izci_localization::wrapAngle;

TEST(MotionModelTest, ComputeMapToOdomExactSE2)
{
  const Pose2D map_to_base{4.00, 0.05, M_PI / 2.0};
  const Pose2D odom_to_base{2.10, -1.30, 0.35};

  const Pose2D map_to_odom = computeMapToOdom(map_to_base, odom_to_base);

  // T_map_odom * T_odom_base == T_map_base sağlaması
  const double c = std::cos(map_to_odom.theta);
  const double s = std::sin(map_to_odom.theta);
  const double rec_x = map_to_odom.x + odom_to_base.x * c - odom_to_base.y * s;
  const double rec_y = map_to_odom.y + odom_to_base.x * s + odom_to_base.y * c;
  const double rec_theta = wrapAngle(map_to_odom.theta + odom_to_base.theta);

  EXPECT_NEAR(rec_x, map_to_base.x, 1e-9);
  EXPECT_NEAR(rec_y, map_to_base.y, 1e-9);
  EXPECT_NEAR(wrapAngle(rec_theta - map_to_base.theta), 0.0, 1e-9);
}

TEST(MotionModelTest, ZeroAlphaProducesDeterministicPose)
{
  const MotionAlphaParams zero_alphas{0.0, 0.0, 0.0, 0.0};
  const Pose2D prev_odom{0.0, 0.0, 0.0};
  const Pose2D curr_odom{1.5, 0.5, 0.4};
  std::mt19937 rng(123u);

  for (int i = 0; i < 100; ++i) {
    const Pose2D p = sampleOdometryMotionModel(prev_odom, prev_odom, curr_odom, zero_alphas, rng);
    EXPECT_NEAR(p.x, curr_odom.x, 1e-9);
    EXPECT_NEAR(p.y, curr_odom.y, 1e-9);
    EXPECT_NEAR(wrapAngle(p.theta - curr_odom.theta), 0.0, 1e-9);
  }
}

TEST(MotionModelTest, HighRotationAlphaSpreadsArc)
{
  const MotionAlphaParams high_rot_alphas{0.0, 0.25, 0.0, 0.0};
  std::mt19937 rng(99u);

  // 5 adımda ileri sürüş: alpha2 yüksek olduğu için y ekseninde yay şeklinde yayılma oluşmalı
  std::vector<Pose2D> particles(200, Pose2D{0.0, 0.0, 0.0});
  for (int step = 0; step < 5; ++step) {
    const Pose2D prev_odom{1.0 * step, 0.0, 0.0};
    const Pose2D curr_odom{1.0 * (step + 1), 0.0, 0.0};
    for (auto & p : particles) {
      p = sampleOdometryMotionModel(p, prev_odom, curr_odom, high_rot_alphas, rng);
    }
  }

  double mean_y = 0.0;
  for (const auto & p : particles) {
    mean_y += p.y;
  }
  mean_y /= static_cast<double>(particles.size());

  double var_y = 0.0;
  for (const auto & p : particles) {
    var_y += (p.y - mean_y) * (p.y - mean_y);
  }
  var_y /= static_cast<double>(particles.size());

  EXPECT_GT(var_y, 0.05);
}
