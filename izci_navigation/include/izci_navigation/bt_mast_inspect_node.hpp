#ifndef IZCI_NAVIGATION__BT_MAST_INSPECT_NODE_HPP_
#define IZCI_NAVIGATION__BT_MAST_INSPECT_NODE_HPP_

#include <memory>
#include <string>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/condition_node.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>

namespace izci_navigation
{

class InspectTargetMastAction : public BT::SyncActionNode
{
public:
  InspectTargetMastAction(
    const std::string & xml_tag_name,
    const BT::NodeConfiguration & conf);

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "Ulasilan hedef pozu"),
      BT::InputPort<std::string>("target_frame", "map", "Referans cerceve"),
      BT::InputPort<std::string>("camera_frame", "eo_camera_link", "Kule EO kamera cercevesi"),
      BT::OutputPort<std::string>("mast_report", "Raporlanan 3B kamera gozetleme ozeti"),
    };
  }

  BT::NodeStatus tick() override;
};

class CheckSlipCondition : public BT::ConditionNode
{
public:
  CheckSlipCondition(
    const std::string & xml_tag_name,
    const BT::NodeConfiguration & conf);

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("max_slip_ratio", 0.45, "Azami boyuna patinaj esigi"),
      BT::InputPort<double>("wheel_vx", 0.0, "Tekerlek enkoder hizi (m/s)"),
      BT::InputPort<double>("ekf_vx", 0.0, "EKF hizi (m/s)"),
    };
  }

  BT::NodeStatus tick() override;
};

}  // namespace izci_navigation

#endif  // IZCI_NAVIGATION__BT_MAST_INSPECT_NODE_HPP_
