#ifndef IZCI_CONTROLLER__DIFFERENTIAL_CONTROLLER_HPP_
#define IZCI_CONTROLLER__DIFFERENTIAL_CONTROLLER_HPP_

#include <Eigen/Dense>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <vector>

namespace izci_controller
{

class DifferentialController : public rclcpp::Node
{
public:
  explicit DifferentialController(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  // wheel_radius ve wheel_separation'dan M_s ve M_s^-1 matrislerini hesaplar
  void updateConversionMatrices();

  // /izci/cmd_vel (TwistStamped) geldiğinde ters kinematikle [sağ, sol] rad/s yayınlar
  void velocityCallback(const geometry_msgs::msg::TwistStamped::SharedPtr msg);

  // Çalışma zamanı parametre değişikliklerini doğrular (<= 0 reddedilir)
  rcl_interfaces::msg::SetParametersResult parametersCallback(
    const std::vector<rclcpp::Parameter> & parameters);

  double wheel_radius_;
  double wheel_separation_;
  double max_wheel_speed_;

  // M_s (ileri kinematik) ve M_s^-1 (ters kinematik)
  Eigen::Matrix2d speed_conversion_;
  Eigen::Matrix2d speed_conversion_inv_;

  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr vel_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr wheel_cmd_pub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
};

}  // namespace izci_controller

#endif  // IZCI_CONTROLLER__DIFFERENTIAL_CONTROLLER_HPP_
