#ifndef LIMIT_ES_BT_NODE_H
#define LIMIT_ES_BT_NODE_H

#include "behaviortree_cpp/condition_node.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

class LimitEsBTNode : public BT::ConditionNode
{
public:
  LimitEsBTNode(const std::string& name, const BT::NodeConfig& config,
                rclcpp::Node::SharedPtr ros_node)
    : BT::ConditionNode(name, config)
  {
    sub_ = ros_node->create_subscription<std_msgs::msg::Bool>(
      "/labActESP/limitES", 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) { engaged_ = msg->data; });
  }

  static BT::PortsList providedPorts() { return {}; }

  BT::NodeStatus tick() override
  {
    return engaged_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_;
  bool engaged_ = false;
};

#endif // LIMIT_ES_BT_NODE_H
