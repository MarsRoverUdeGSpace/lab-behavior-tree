#ifndef SV_CUBE_ANG_BT_NODE_H
#define SV_CUBE_ANG_BT_NODE_H

#include <chrono>
#include <thread>
#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/u_int8.hpp"

class SvCubeAngBTNode : public BT::SyncActionNode
{
public:
  SvCubeAngBTNode(const std::string& name, const BT::NodeConfig& config,
                  rclcpp::Node::SharedPtr ros_node)
    : BT::SyncActionNode(name, config), ros_node_(ros_node)
  {
    publisher_ = ros_node_->create_publisher<std_msgs::msg::UInt8>("/labActESP/svCubeAng", 10);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<uint8_t>("angle", 0, "Cube servo angle (0-180)")
    };
  }

  BT::NodeStatus tick() override
  {
    std_msgs::msg::UInt8 msg;
    msg.data = getInput<uint8_t>("angle").value();
    for (int i = 0; i < 5; ++i) {
      publisher_->publish(msg);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return BT::NodeStatus::SUCCESS;
  }

private:
  rclcpp::Node::SharedPtr ros_node_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr publisher_;
};

#endif // SV_CUBE_ANG_BT_NODE_H
