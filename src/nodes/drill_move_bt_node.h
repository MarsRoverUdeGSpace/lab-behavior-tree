#ifndef DRILL_MOVE_BT_NODE_H
#define DRILL_MOVE_BT_NODE_H

#include <chrono>
#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/u_int8.hpp"

class DrillMoveBTNode : public BT::StatefulActionNode
{
public:
  DrillMoveBTNode(const std::string& name, const BT::NodeConfig& config,
                  rclcpp::Node::SharedPtr ros_node)
    : BT::StatefulActionNode(name, config), ros_node_(ros_node)
  {
    move_pub_ = ros_node_->create_publisher<std_msgs::msg::Bool>("/labActESP/rcMoveMtr2", 10);
    stop_pub_ = ros_node_->create_publisher<std_msgs::msg::UInt8>("/labActESP/rcStop", 10);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<bool>("direction", true, "true=clockwise, false=counterclockwise"),
      BT::InputPort<unsigned>("duration_ms", 0, "Duration in ms (0 = run indefinitely)")
    };
  }

  BT::NodeStatus onStart() override
  {
    duration_ms_ = getInput<unsigned>("duration_ms").value();
    direction_ = getInput<bool>("direction").value();

    publishDirection();
    start_time_ = std::chrono::steady_clock::now();
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    // Republish every tick to combat micro-ROS packet loss
    publishDirection();

    if (duration_ms_ == 0) {
      return BT::NodeStatus::RUNNING;
    }
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - start_time_).count();
    if (static_cast<unsigned>(elapsed) >= duration_ms_) {
      stopMotor();
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    stopMotor();
  }

private:
  void publishDirection()
  {
    std_msgs::msg::Bool msg;
    msg.data = direction_;
    move_pub_->publish(msg);
  }

  void stopMotor()
  {
    std_msgs::msg::UInt8 msg;
    msg.data = 2;  // RcStop target=2 (drill motor)
    stop_pub_->publish(msg);
  }

  rclcpp::Node::SharedPtr ros_node_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr move_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr stop_pub_;
  std::chrono::steady_clock::time_point start_time_;
  unsigned duration_ms_ = 0;
  bool direction_ = true;
};

#endif // DRILL_MOVE_BT_NODE_H
