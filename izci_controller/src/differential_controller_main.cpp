#include "izci_controller/differential_controller.hpp"

#include <memory>
#include <rclcpp/rclcpp.hpp>

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<izci_controller::DifferentialController>());
  rclcpp::shutdown();
  return 0;
}
