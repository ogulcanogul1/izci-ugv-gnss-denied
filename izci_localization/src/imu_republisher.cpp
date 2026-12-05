#include <functional>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <string>

namespace izci_localization
{

class ImuRepublisher : public rclcpp::Node
{
public:
  ImuRepublisher()
  : Node("imu_republisher")
  {
    target_frame_id_ = declare_parameter<std::string>("target_frame_id", "imu_link");
    default_angular_vel_var_ = declare_parameter<double>("default_angular_vel_var", 4.0e-6);
    default_linear_acc_var_ = declare_parameter<double>("default_linear_acc_var", 4.0e-4);

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/imu/out",
      rclcpp::SensorDataQoS(),
      std::bind(&ImuRepublisher::imuCallback, this, std::placeholders::_1));

    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(
      "/imu/ekf",
      rclcpp::QoS(10));

    RCLCPP_INFO(
      get_logger(),
      "ImuRepublisher baslatildi: /imu/out -> /imu/ekf (frame_id=%s)",
      target_frame_id_.c_str());
  }

private:
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    auto out = *msg;

    // Scoped Gazebo frame adını URDF'deki standart frame adına dönüştür
    out.header.frame_id = target_frame_id_;

    // Orientation ölçümü kullanılmıyor (-1 -> robot_localization orientation'ı yok sayar)
    out.orientation_covariance[0] = -1.0;

    // Açısal hız kovaryansı sıfır geldiyse güvenli varsayılan varyansı ata
    if (out.angular_velocity_covariance[0] <= 0.0) {
      out.angular_velocity_covariance.fill(0.0);
      out.angular_velocity_covariance[0] = default_angular_vel_var_;
      out.angular_velocity_covariance[4] = default_angular_vel_var_;
      out.angular_velocity_covariance[8] = default_angular_vel_var_;
    }

    // Doğrusal ivme kovaryansı sıfır geldiyse güvenli varsayılan varyansı ata
    if (out.linear_acceleration_covariance[0] <= 0.0) {
      out.linear_acceleration_covariance.fill(0.0);
      out.linear_acceleration_covariance[0] = default_linear_acc_var_;
      out.linear_acceleration_covariance[4] = default_linear_acc_var_;
      out.linear_acceleration_covariance[8] = default_linear_acc_var_;
    }

    imu_pub_->publish(out);
  }

  std::string target_frame_id_;
  double default_angular_vel_var_;
  double default_linear_acc_var_;

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
};

}  // namespace izci_localization

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<izci_localization::ImuRepublisher>());
  rclcpp::shutdown();
  return 0;
}
