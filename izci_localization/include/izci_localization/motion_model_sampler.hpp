#ifndef IZCI_LOCALIZATION__MOTION_MODEL_SAMPLER_HPP_
#define IZCI_LOCALIZATION__MOTION_MODEL_SAMPLER_HPP_

#include <random>
#include <vector>

#include <geometry_msgs/msg/pose_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

namespace izci_localization
{

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double theta{0.0};
};

struct MotionAlphaParams
{
  double alpha1{0.10};  // Dönüşten kaynaklanan dönüş gürültüsü
  double alpha2{0.10};  // İlerlemeden kaynaklanan dönüş gürültüsü
  double alpha3{0.15};  // İlerlemeden kaynaklanan öteleme gürültüsü
  double alpha4{0.10};  // Dönüşten kaynaklanan öteleme gürültüsü
};

// Açıyı [-pi, pi] aralığına sarar
double wrapAngle(double angle);

// REP-105 SE(2) çözücüsü: T_map_odom = T_map_base * T_odom_base^-1
Pose2D computeMapToOdom(const Pose2D & map_to_base, const Pose2D & odom_to_base);

// İki pose arasındaki (rot1, trans, rot2) hareketini alpha1..alpha4 gürültüsüyle örnekler
Pose2D sampleOdometryMotionModel(
  const Pose2D & prev_particle,
  const Pose2D & prev_odom,
  const Pose2D & curr_odom,
  const MotionAlphaParams & alphas,
  std::mt19937 & rng);

class MotionModelSamplerNode : public rclcpp::Node
{
public:
  explicit MotionModelSamplerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);

  int num_particles_{300};
  MotionAlphaParams alphas_;
  std::mt19937 rng_;

  bool has_prev_odom_{false};
  Pose2D prev_odom_;
  std::vector<Pose2D> particles_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr particles_pub_;
};

}  // namespace izci_localization

#endif  // IZCI_LOCALIZATION__MOTION_MODEL_SAMPLER_HPP_
