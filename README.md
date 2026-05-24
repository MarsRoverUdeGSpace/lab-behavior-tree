# bt_excavation

ROS2 Behavior Tree package for controlling an excavation robot. This package acts as the **high-level decision layer** — it runs a behavior tree that sends commands to the robot's hardware via ROS2 topics, which are consumed by an ESP32 running micro-ROS firmware.

---

## Architecture

```
bt_excavation (this package)
        |
        | ROS2 Topics (/actionESP/*)
        |
ESP32 micro-ROS firmware
        |
  Hardware Drivers (motors, servos, pumps)
```

The behavior tree logic is defined in an XML file. At runtime, the tree is ticked at 10 Hz and each active node publishes a command to the corresponding ROS2 topic. The ESP32 firmware subscribes to those topics and drives the hardware accordingly.

---

## Dependencies

- ROS2 (tested with Humble)
- [BehaviorTree.CPP v4](https://github.com/BehaviorTree/BehaviorTree.CPP)
- `rclcpp`
- `std_msgs`
- `ament_index_cpp`

---

## Build

```bash
# From your ROS2 workspace root
colcon build --packages-select bt_excavation
source install/setup.bash
```

---

## Run

```bash
ros2 run bt_excavation bt_node
```

Make sure the ESP32 micro-ROS agent is running and connected before launching:

```bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

---

## Behavior Tree

The tree is defined in:

```
behavior_trees/excavation_tree.xml
```

It is loaded at runtime using `ament_index` to resolve the installed package path. The tree is ticked once per loop iteration at **10 Hz** and runs until it reaches `SUCCESS` or `FAILURE`, or until the ROS2 node is shut down.

### XML structure

```xml
<?xml version="1.0"?>
<root main_tree_to_execute="MainTree" BTCPP_format="4">
  <BehaviorTree ID="MainTree">
    <Sequence>
      <!-- Add your nodes here -->
    </Sequence>
  </BehaviorTree>
</root>
```

---

## Available BT Nodes

All nodes are **synchronous action nodes** (`SyncActionNode`) — they publish a single message and immediately return `SUCCESS`.

### Motor Control (RoboClaw)

| XML Tag | Topic | Port | Type | Description |
|---------|-------|------|------|-------------|
| `<MoveWorm>` | `/actionESP/rcMoveMtr1` | `direction` | `bool` | Worm motor rotation: `true`=clockwise, `false`=counterclockwise |
| `<MoveDrill>` | `/actionESP/rcMoveMtr2` | `direction` | `bool` | Drill motor rotation: `true`=clockwise, `false`=counterclockwise |
| `<RcVelMtr1>` | `/actionESP/rcVelMtr1` | `velocity` | `uint8` | Worm motor speed (0–127) |
| `<RcVelMtr2>` | `/actionESP/rcVelMtr2` | `velocity` | `uint8` | Drill motor speed (0–127) |
| `<RcStop>` | `/actionESP/rcStop` | `target` | `uint8` | Stop RoboClaw: `0`=both, `1`=motor1, `2`=motor2 |

### Servo Control

| XML Tag | Topic | Port | Type | Description |
|---------|-------|------|------|-------------|
| `<SvDispAng>` | `/actionESP/svDispAng` | `angle` | `uint8` | Display servo angle (0–180°) |
| `<SvCubeAng>` | `/actionESP/svCubeAng` | `angle` | `uint8` | Cube servo angle (0–180°) |

### H-Bridge Pump

| XML Tag | Topic | Port | Type | Description |
|---------|-------|------|------|-------------|
| `<HmMove>` | `/actionESP/hmMove` | `mode` | `uint8` | Pump direction: `0`=stop, `1`=forward, `2`=reverse |
| `<HmSpwm>` | `/actionESP/hmSpwm10B` | `pwm` | `int16` | Pump PWM value (10-bit signed) |

### Emergency

| XML Tag | Topic | Port | Type | Description |
|---------|-------|------|------|-------------|
| `<StopRobo>` | `/actionESP/STOP` | `stop` | `bool` | Emergency stop all systems (`true`=stop) |

---

## Usage Example

```xml
<Sequence>
  <!-- Set drill speed then spin clockwise -->
  <RcVelMtr2 velocity="80"/>
  <MoveDrill direction="true"/>

  <!-- Set worm speed then move forward -->
  <RcVelMtr1 velocity="60"/>
  <MoveWorm direction="true"/>

  <!-- Activate pump forward -->
  <HmMove mode="1"/>

  <!-- Stop everything -->
  <RcStop target="0"/>
  <StopRobo stop="true"/>
</Sequence>
```

---

## Project Structure

```
bt_excavation/
├── behavior_trees/
│   └── excavation_tree.xml       # Behavior tree definition (edit this)
├── src/
│   ├── main.cpp                  # Entry point, node registration, tree execution
│   └── nodes/
│       ├── move_worm_bt_node.h   # MoveWorm
│       ├── move_drill_bt_node.h  # MoveDrill
│       ├── rc_vel_mtr1_bt_node.h # RcVelMtr1
│       ├── rc_vel_mtr2_bt_node.h # RcVelMtr2
│       ├── rc_stop_bt_node.h     # RcStop
│       ├── sv_disp_ang_bt_node.h # SvDispAng
│       ├── sv_cube_ang_bt_node.h # SvCubeAng
│       ├── hm_move_bt_node.h     # HmMove
│       ├── hm_spwm_bt_node.h     # HmSpwm
│       └── stop_robo_bt_node.h   # StopRobo
├── CMakeLists.txt
├── package.xml
└── SYSTEM_ANALYSIS.md            # ESP32 firmware interface reference
```

---

## Adding a New BT Node

1. Create `src/nodes/my_node_bt_node.h` following the same pattern as existing nodes
2. Include the header in `src/main.cpp`
3. Register it: `factory.registerNodeType<MyNodeBTNode>("MyNode");`
4. Use `<MyNode port="value"/>` in the XML

Refer to `SYSTEM_ANALYSIS.md` for the full list of available ROS2 topics exposed by the ESP32 firmware.
