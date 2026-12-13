#include "izci_navigation/bt_mast_inspect_node.hpp"

#include <cmath>
#include <iomanip>
#include <sstream>

#include <behaviortree_cpp/bt_factory.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/exceptions.h>

namespace izci_navigation
{

InspectTargetMastAction::InspectTargetMastAction(
  const std::string & xml_tag_name,
  const BT::NodeConfiguration & conf)
: BT::SyncActionNode(xml_tag_name, conf)
{
}

BT::NodeStatus InspectTargetMastAction::tick()
{
  std::string target_frame = "map";
  std::string camera_frame = "eo_camera_link";
  (void)getInput("target_frame", target_frame);
  (void)getInput("camera_frame", camera_frame);

  rclcpp::Node::SharedPtr node;
  (void)config().blackboard->get("node", node);

  std::shared_ptr<tf2_ros::Buffer> tf_buffer;
  (void)config().blackboard->get("tf", tf_buffer);

  double cam_x = 0.0;
  double cam_y = 0.0;
  double cam_z = 0.36;
  bool tf_ok = false;

  if (tf_buffer) {
    try {
      const geometry_msgs::msg::TransformStamped tf_stamped =
        tf_buffer->lookupTransform(target_frame, camera_frame, tf2::TimePointZero);
      cam_x = tf_stamped.transform.translation.x;
      cam_y = tf_stamped.transform.translation.y;
      cam_z = tf_stamped.transform.translation.z;
      tf_ok = true;
    } catch (const tf2::TransformException & ex) {
      if (node) {
        RCLCPP_WARN(node->get_logger(), "InspectTargetMast TF hatasi: %s", ex.what());
      }
    }
  }

  std::ostringstream oss;
  oss << std::fixed << std::setprecision(2)
      << "EO_MAST_INSPECT [" << target_frame << " -> " << camera_frame << "] "
      << "x=" << cam_x << " m, y=" << cam_y << " m, z=" << cam_z << " m"
      << (tf_ok ? " (TF_OK)" : " (FALLBACK)");
  const std::string report = oss.str();

  setOutput("mast_report", report);

  if (node) {
    auto pub = node->create_publisher<std_msgs::msg::String>(
      "/izci/recon_mast_log", rclcpp::QoS(10));
    std_msgs::msg::String msg;
    msg.data = report;
    pub->publish(msg);
    RCLCPP_INFO(node->get_logger(), "%s", report.c_str());
  }

  return BT::NodeStatus::SUCCESS;
}

CheckSlipCondition::CheckSlipCondition(
  const std::string & xml_tag_name,
  const BT::NodeConfiguration & conf)
: BT::ConditionNode(xml_tag_name, conf)
{
}

BT::NodeStatus CheckSlipCondition::tick()
{
  double max_slip_ratio = 0.45;
  double wheel_vx = 0.0;
  double ekf_vx = 0.0;
  (void)getInput("max_slip_ratio", max_slip_ratio);
  (void)getInput("wheel_vx", wheel_vx);
  (void)getInput("ekf_vx", ekf_vx);

  const double denom = std::max(0.10, std::abs(wheel_vx));
  const double slip_ratio = std::abs(wheel_vx - ekf_vx) / denom;

  if (slip_ratio > max_slip_ratio) {
    rclcpp::Node::SharedPtr node;
    if (config().blackboard->get("node", node) && node) {
      RCLCPP_WARN(
        node->get_logger(),
        "CheckSlipCondition: yuksek boyuna patinaj (slip=%.2f > %.2f)",
        slip_ratio, max_slip_ratio);
    }
    return BT::NodeStatus::FAILURE;
  }

  return BT::NodeStatus::SUCCESS;
}

}  // namespace izci_navigation

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<izci_navigation::InspectTargetMastAction>("InspectTargetMast");
  factory.registerNodeType<izci_navigation::CheckSlipCondition>("CheckSlipCondition");
}
