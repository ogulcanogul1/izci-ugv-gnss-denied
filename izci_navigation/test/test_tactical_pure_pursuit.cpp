#include <gtest/gtest.h>

#include <cmath>
#include <nav2_core/controller_exceptions.hpp>

#include "izci_navigation/tactical_pure_pursuit_controller.hpp"

using izci_navigation::computePurePursuitControl;
using izci_navigation::PurePursuitOutput;
using izci_navigation::PurePursuitParams;

TEST(TacticalPurePursuitTest, ExactCurvatureCalculation)
{
  PurePursuitParams params;
  params.desired_linear_vel = 0.60;
  params.curvature_reg_gain = 0.60;

  // (0.40, 0.30) -> Ld = 0.50 -> kappa = 2 * 0.30 / 0.25 = +2.40 m^-1
  const PurePursuitOutput out = computePurePursuitControl(0.40, 0.30, 2.0, 0.0, params);
  EXPECT_NEAR(out.curvature, 2.40, 1e-6);
  EXPECT_FALSE(out.rotate_in_place);
  EXPECT_NEAR(out.linear_x, 0.60 / (1.0 + 0.60 * 2.40), 1e-6);
  EXPECT_NEAR(out.angular_z, out.linear_x * 2.40, 1e-6);
}

TEST(TacticalPurePursuitTest, CurvatureAndCostSlowDown)
{
  PurePursuitParams params;
  params.desired_linear_vel = 0.80;
  params.curvature_reg_gain = 0.60;

  // Keskin viraj + yüksek maliyet (c_arc_max = 200)
  const PurePursuitOutput out = computePurePursuitControl(0.40, 0.30, 2.0, 200.0, params);
  EXPECT_LT(out.linear_x, 0.5 * params.desired_linear_vel);
}

TEST(TacticalPurePursuitTest, RotateInPlaceForLargeHeadingError)
{
  PurePursuitParams params;
  params.rotate_to_heading_threshold_rad = 1.10;

  // Hedef arkada (alpha = 2.2 rad > 1.10 rad)
  const double lx = std::cos(2.2);
  const double ly = std::sin(2.2);
  const PurePursuitOutput out = computePurePursuitControl(lx, ly, 2.0, 0.0, params);

  EXPECT_TRUE(out.rotate_in_place);
  EXPECT_DOUBLE_EQ(out.linear_x, 0.0);
  EXPECT_GT(out.angular_z, 0.0);
}

TEST(TacticalPurePursuitTest, CollisionOnArcThrowsNoValidControl)
{
  PurePursuitParams params;
  auto lethal_fn = [](double x, double /*y*/) -> unsigned char {
      return (x > 0.20) ? 254 : 0;
    };

  EXPECT_THROW(
    computePurePursuitControl(0.80, 0.0, 2.0, 0.0, params, lethal_fn),
    nav2_core::NoValidControl);
}
