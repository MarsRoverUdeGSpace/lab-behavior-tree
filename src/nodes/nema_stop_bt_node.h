#ifndef NEMA_STOP_BT_NODE_H
#define NEMA_STOP_BT_NODE_H

#include <chrono>
#include <thread>
#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/u_int8.hpp"

class NemaStopBTNode : public BT::SyncActionNode
{
public:
  NemaStopBTNode(const std::string& name, const BT::NodeConfig& config,
                 rclcpp::Node::SharedPtr ros_node)
    : BT::SyncActionNode(name, config), ros_node_(ros_node)
  {
    publisher_ = ros_node_->create_publisher<std_msgs::msg::UInt8>("/labActESP/nemaStop", 10);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<uint8_t>("target", 0, "0=EX, 1=ES, 2=BA, 3=AX")
    };
  }

  BT::NodeStatus tick() override
  {
    std_msgs::msg::UInt8 msg;
    msg.data = getInput<uint8_t>("target").value();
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

#endif // NEMA_STOP_BT_NODE_H
