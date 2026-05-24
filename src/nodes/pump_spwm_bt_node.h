#ifndef PUMP_SPWM_BT_NODE_H
#define PUMP_SPWM_BT_NODE_H

#include <chrono>
#include "behaviortree_cpp/action_node.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int16.hpp"

class PumpSpwmBTNode : public BT::StatefulActionNode
{
public:
  PumpSpwmBTNode(const std::string& name, const BT::NodeConfig& config,
                 rclcpp::Node::SharedPtr ros_node)
    : BT::StatefulActionNode(name, config), ros_node_(ros_node)
  {
    publisher_ = ros_node_->create_publisher<std_msgs::msg::Int16>("/labActESP/hmSpwm10B", 10);
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<int16_t>("pwm", 0, "PWM value (10-bit signed)"),
      BT::InputPort<unsigned>("duration_ms", 0, "Duration in ms (0 = run indefinitely)")
    };
  }

  BT::NodeStatus onStart() override
  {
    duration_ms_ = getInput<unsigned>("duration_ms").value();
    pwm_ = getInput<int16_t>("pwm").value();

    publishPwm();
    start_time_ = std::chrono::steady_clock::now();
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    publishPwm();

    if (duration_ms_ == 0) {
      return BT::NodeStatus::RUNNING;
    }
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - start_time_).count();
    if (static_cast<unsigned>(elapsed) >= duration_ms_) {
      stopPwm();
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    stopPwm();
  }

private:
  void publishPwm()
  {
    std_msgs::msg::Int16 msg;
    msg.data = pwm_;
    publisher_->publish(msg);
  }

  void stopPwm()
  {
    std_msgs::msg::Int16 msg;
    msg.data = 0;
    publisher_->publish(msg);
  }

  rclcpp::Node::SharedPtr ros_node_;
  rclcpp::Publisher<std_msgs::msg::Int16>::SharedPtr publisher_;
  std::chrono::steady_clock::time_point start_time_;
  unsigned duration_ms_ = 0;
  int16_t pwm_ = 0;
};

#endif // PUMP_SPWM_BT_NODE_H
