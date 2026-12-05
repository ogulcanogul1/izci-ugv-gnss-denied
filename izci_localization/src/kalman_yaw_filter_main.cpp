#include "izci_localization/kalman_yaw_filter.hpp"

#include <memory>
#include <rclcpp/rclcpp.hpp>

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<izci_localization::KalmanYawFilter>());
  rclcpp::shutdown();
  return 0;
}
