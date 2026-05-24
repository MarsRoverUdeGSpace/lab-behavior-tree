#ifndef STOP_ROBO_BT_NODE_H
#define STOP_ROBO_BT_NODE_H

#include <chrono>
#include <thread>
#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

class StopRoboBTNode : public BT::SyncActionNode
{
public:
  StopRoboBTNode(const std::string& name, const BT::NodeConfig& config,
                 rclcpp::Node::SharedPtr ros_node)
    : BT::SyncActionNode(name, config), ros_node_(ros_node)
  {
    publisher_ = ros_node_->create_publisher<std_msgs::msg::Bool>("/labActESP/STOP", 10);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<bool>("stop", true, "Emergency stop all systems (true=stop)")
    };
  }

  BT::NodeStatus tick() override
  {
    std_msgs::msg::Bool msg;
    msg.data = getInput<bool>("stop").value();
    for (int i = 0; i < 5; ++i) {
      publisher_->publish(msg);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return BT::NodeStatus::SUCCESS;
  }

private:
  rclcpp::Node::SharedPtr ros_node_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr publisher_;
};

#endif // STOP_ROBO_BT_NODE_H
