#ifndef NEMA_EX_BT_NODE_H
#define NEMA_EX_BT_NODE_H

#include <chrono>
#include <thread>
#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "my_msgs/msg/nema_cmd.hpp"

class NemaExBTNode : public BT::SyncActionNode
{
public:
  NemaExBTNode(const std::string& name, const BT::NodeConfig& config,
               rclcpp::Node::SharedPtr ros_node)
    : BT::SyncActionNode(name, config), ros_node_(ros_node)
  {
    publisher_ = ros_node_->create_publisher<my_msgs::msg::NemaCMD>("/labActESP/nemaEX", 10);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<bool>("direction", true, "Rotation direction (driver-defined CW/CCW)"),
      BT::InputPort<uint32_t>("steps", 0, "Number of steps to perform")
    };
  }

  BT::NodeStatus tick() override
  {
    my_msgs::msg::NemaCMD msg;
    msg.direccion = getInput<bool>("direction").value();
    msg.pasos = getInput<uint32_t>("steps").value();
    for (int i = 0; i < 5; ++i) {
      publisher_->publish(msg);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return BT::NodeStatus::SUCCESS;
  }

private:
  rclcpp::Node::SharedPtr ros_node_;
  rclcpp::Publisher<my_msgs::msg::NemaCMD>::SharedPtr publisher_;
};

#endif // NEMA_EX_BT_NODE_H
