#include <gtest/gtest.h>

#include <memory>
#include <string>

#include <behaviortree_cpp/bt_factory.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>

#include "izci_navigation/bt_mast_inspect_node.hpp"

TEST(BtNodesTest, InspectTargetMastReadsTfAndWritesBlackboard)
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }

  auto clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  auto tf_buffer = std::make_shared<tf2_ros::Buffer>(clock);

  geometry_msgs::msg::TransformStamped tf_msg;
  tf_msg.header.stamp = clock->now();
  tf_msg.header.frame_id = "map";
  tf_msg.child_frame_id = "eo_camera_link";
  tf_msg.transform.translation.x = 6.20;
  tf_msg.transform.translation.y = 0.00;
  tf_msg.transform.translation.z = 0.36;
  tf_msg.transform.rotation.w = 1.0;
  tf_buffer->setTransform(tf_msg, "test_authority", true);

  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<izci_navigation::InspectTargetMastAction>("InspectTargetMast");
  factory.registerNodeType<izci_navigation::CheckSlipCondition>("CheckSlipCondition");

  const std::string xml_text = R"(
    <root BTCPP_format="4" main_tree_to_execute="TestTree">
      <BehaviorTree ID="TestTree">
        <Sequence>
          <CheckSlipCondition max_slip_ratio="0.45" wheel_vx="0.50" ekf_vx="0.48"/>
          <InspectTargetMast target_frame="map" camera_frame="eo_camera_link" mast_report="{mast_report}"/>
        </Sequence>
      </BehaviorTree>
    </root>
  )";

  auto blackboard = BT::Blackboard::create();
  blackboard->set("tf", tf_buffer);

  auto tree = factory.createTreeFromText(xml_text, blackboard);
  const BT::NodeStatus status = tree.tickOnce();
  EXPECT_EQ(status, BT::NodeStatus::SUCCESS);

  std::string report;
  ASSERT_TRUE(blackboard->get("mast_report", report));
  EXPECT_NE(report.find("6.20"), std::string::npos);
  EXPECT_NE(report.find("0.36"), std::string::npos);

  rclcpp::shutdown();
}
