#include <behaviortree_cpp/bt_factory.h>
#include <rclcpp/rclcpp.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include "nodes/drill_move_bt_node.h"
#include "nodes/worm_move_bt_node.h"
#include "nodes/drill_vel_bt_node.h"
#include "nodes/worm_vel_bt_node.h"
#include "nodes/pump_move_bt_node.h"
#include "nodes/pump_spwm_bt_node.h"
#include "nodes/sv_disp_ang_bt_node.h"
#include "nodes/sv_cube_ang_bt_node.h"
#include "nodes/rc_stop_bt_node.h"
#include "nodes/stop_robo_bt_node.h"
#include "nodes/nema_stop_bt_node.h"
#include "nodes/nema_ex_bt_node.h"
#include "nodes/nema_es_bt_node.h"
#include "nodes/nema_ba_bt_node.h"
#include "nodes/nema_ax_bt_node.h"
#include "nodes/limit_ex_bt_node.h"
#include "nodes/limit_es_bt_node.h"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("bt_excavation_node");

  BT::BehaviorTreeFactory factory;

  // Stateful (time-based) action nodes
  factory.registerNodeType<WormMoveBTNode>("WormMove", node);
  factory.registerNodeType<DrillMoveBTNode>("DrillMove", node);
  factory.registerNodeType<PumpMoveBTNode>("PumpMove", node);
  factory.registerNodeType<PumpSpwmBTNode>("PumpSpwm", node);

  // Synchronous setpoint nodes
  factory.registerNodeType<WormVelBTNode>("WormVel", node);
  factory.registerNodeType<DrillVelBTNode>("DrillVel", node);
  factory.registerNodeType<SvDispAngBTNode>("SvDispAng", node);
  factory.registerNodeType<SvCubeAngBTNode>("SvCubeAng", node);
  factory.registerNodeType<RcStopBTNode>("RcStop", node);
  factory.registerNodeType<StopRoboBTNode>("StopRobo", node);
  factory.registerNodeType<NemaStopBTNode>("NemaStop", node);
  factory.registerNodeType<NemaExBTNode>("NemaEx", node);
  factory.registerNodeType<NemaEsBTNode>("NemaEs", node);
  factory.registerNodeType<NemaBaBTNode>("NemaBa", node);
  factory.registerNodeType<NemaAxBTNode>("NemaAx", node);

  // Condition nodes (limit switches)
  factory.registerNodeType<LimitExBTNode>("LimitEx", node);
  factory.registerNodeType<LimitEsBTNode>("LimitEs", node);

  auto pkg_path = ament_index_cpp::get_package_share_directory("bt_excavation");
  //std::string xml_path = pkg_path + "/behavior_trees/excavation_tree.xml";
  //std::string xml_path = pkg_path + "/behavior_trees/up.xml";
  std::string xml_path = pkg_path + "/behavior_trees/excavation_sequence.xml";


  auto tree = factory.createTreeFromFile(xml_path);

  rclcpp::Rate rate(20);  // 20 Hz tick = 50ms resolution for time-based nodes

  BT::NodeStatus status = BT::NodeStatus::RUNNING;
  while (rclcpp::ok() && status == BT::NodeStatus::RUNNING)
  {
    status = tree.tickOnce();
    rclcpp::spin_some(node);
    rate.sleep();
  }

  RCLCPP_INFO(node->get_logger(), "Behavior tree finished with status: %s",
              status == BT::NodeStatus::SUCCESS ? "SUCCESS" : "FAILURE");

  rclcpp::shutdown();
  return 0;
}
