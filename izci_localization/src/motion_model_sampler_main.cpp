#include <memory>
#include <rclcpp/rclcpp.hpp>
#include "izci_localization/motion_model_sampler.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<izci_localization::MotionModelSamplerNode>());
  rclcpp::shutdown();
  return 0;
}
