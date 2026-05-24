#ifndef PUMP_MOVE_BT_NODE_H
#define PUMP_MOVE_BT_NODE_H

#include <chrono>
#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/u_int8.hpp"

class PumpMoveBTNode : public BT::StatefulActionNode
{
public:
  PumpMoveBTNode(const std::string& name, const BT::NodeConfig& config,
                 rclcpp::Node::SharedPtr ros_node)
    : BT::StatefulActionNode(name, config), ros_node_(ros_node)
  {
    publisher_ = ros_node_->create_publisher<std_msgs::msg::UInt8>("/labActESP/hmMove", 10);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<uint8_t>("mode", 1, "0=stop, 1=forward, 2=reverse"),
      BT::InputPort<unsigned>("duration_ms", 0, "Duration in ms (0 = run indefinitely)")
    };
  }

  BT::NodeStatus onStart() override
  {
    duration_ms_ = getInput<unsigned>("duration_ms").value();
    mode_ = getInput<uint8_t>("mode").value();

    publishMode();
    start_time_ = std::chrono::steady_clock::now();
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    publishMode();

    if (duration_ms_ == 0) {
      return BT::NodeStatus::RUNNING;
    }
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - start_time_).count();
    if (static_cast<unsigned>(elapsed) >= duration_ms_) {
      stopPump();
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    stopPump();
  }

private:
  void publishMode()
  {
    std_msgs::msg::UInt8 msg;
    msg.data = mode_;
    publisher_->publish(msg);
  }

  void stopPump()
  {
    std_msgs::msg::UInt8 msg;
    msg.data = 0;
    publisher_->publish(msg);
  }

  rclcpp::Node::SharedPtr ros_node_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr publisher_;
  std::chrono::steady_clock::time_point start_time_;
  unsigned duration_ms_ = 0;
  uint8_t mode_ = 0;
};

#endif // PUMP_MOVE_BT_NODE_H
