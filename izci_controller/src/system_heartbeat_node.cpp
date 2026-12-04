#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

namespace izci_controller
{

class SystemHeartbeatNode : public rclcpp::Node
{
public:
  SystemHeartbeatNode()
  : Node("system_heartbeat_node"), count_(0)
  {
    publisher_ = this->create_publisher<std_msgs::msg::String>("/izci/heartbeat", 10);
    timer_ = this->create_wall_timer(
      500ms, std::bind(&SystemHeartbeatNode::publishHeartbeat, this));

    RCLCPP_INFO(this->get_logger(), "IZCI system heartbeat started on /izci/heartbeat (2.0 Hz)");
  }

private:
  void publishHeartbeat()
  {
    auto msg = std_msgs::msg::String();
    msg.data = "IZCI_UGV_OK seq=" + std::to_string(++count_);
    publisher_->publish(msg);
  }

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::uint64_t count_;
};

}  // namespace izci_controller

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<izci_controller::SystemHeartbeatNode>());
  rclcpp::shutdown();
  return 0;
}
