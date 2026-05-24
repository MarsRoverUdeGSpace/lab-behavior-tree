# Mars Rover 2026 - System Analysis

## Overview
This document analyzes the Mars Rover 2026 firmware system, which implements a ROS 2 (micro-ROS) based architecture for controlling various rover components including LEDs, servos, DC motors, stepper motors (NEMA), and limit switches. The firmware exposes **two operating modes**:

1. **micro-ROS mode (default)** — all actuators are driven by ROS 2 topics from a connected agent.
2. **Unitary / Serial mode** — micro-ROS entities are torn down and a Serial keyboard interface ([UNITYgen](lib/unitaryLayer/unitaryMode/unitaryMode.cpp)) drives the actuators directly. Used for bench testing without an agent.

Mode switching is triggered by publishing `true` to `/unitaryMode`; returning is done by pressing `R` on the serial terminal (`ESP.restart()`).

## Project Structure
```
.
├── colcon.meta                  # micro-ROS extra packages config
├── platformio.ini               # PlatformIO build config
├── extra_packages/              # External ROS packages (e.g. my_msgs)
├── include/                     # Header files
├── lib/                         # Project libraries
│   ├── drivers/                 # Hardware drivers
│   │   ├── LED48/               # WS2812B LED strip driver
│   │   ├── myLED/               # Simple GPIO LED driver
│   │   ├── myLimit/             # Limit switch driver
│   │   ├── myMtrH/              # H-bridge motor driver (L298N)
│   │   ├── myNema/              # NEMA stepper motor driver
│   │   ├── myPWM/               # PWM utility
│   │   ├── myRoboClaw/          # RoboClaw motor controller
│   │   ├── myServo/             # Servo motor driver
│   │   └── myTimer/             # Timer utility
│   ├── halMicro/                # Hardware Abstraction Layer
│   │   ├── espLayer/            # ESP32 specific layer (driver instances)
│   │   └── halRTOS/             # FreeRTOS integration
│   │       ├── appManager/      # Task & sync-primitive lifecycle
│   │       ├── driversTask/     # Driver command processing
│   │       └── sharedData/      # Inter-task communication structures
│   ├── ros2/                    # ROS 2 integration
│   │   ├── rosConnection/       # ROS connection lifecycle + mode switch
│   │   └── rosNode/             # ROS node implementation
│   └── unitaryLayer/            # Serial-driven "unitary" control mode
│       ├── configNEMA/          # Per-NEMA runtime config (steps / delay / dir)
│       ├── signalMode/          # SIGNALgen: bool flag bridging ROS → Serial-mode
│       └── unitaryMode/         # UNITYgen: keyboard FSM + menu/ submenus
├── src/                         # Application entry point (main.cpp)
└── test/                        # Test files
```

## Core Architecture

### 1. FreeRTOS Task Structure
The system runs **seven** FreeRTOS tasks (see `AppManager::launchTasks` in [appManager.cpp](lib/halMicro/halRTOS/appManager/appManager.cpp)):

| Task           | Priority | Core | Stack | Trigger                                    |
|----------------|----------|------|-------|--------------------------------------------|
| `rosTask`      | 7        | 0    | 32768 | Always running, 10 ms period               |
| `driversTask`  | 6        | 1    | 4096  | Always running, 10 ms period               |
| `servoTask`    | 3        | 1    | 2048  | `ulTaskNotifyTake` (signaled by drivers)   |
| `nemaEXTask`   | 4        | 1    | 2048  | `xSemaphoreTake(semNemaEX)`                |
| `nemaESTask`   | 4        | 1    | 2048  | `xSemaphoreTake(semNemaES)`                |
| `nemaBATask`   | 4        | 1    | 2048  | `xSemaphoreTake(semNemaBA)`                |
| `nemaAXTask`   | 4        | 1    | 2048  | `xSemaphoreTake(semNemaAX)`                |

- `servoTask` runs both servos (`servoDisp`, `servoCube`) until they reach their target angle, then blocks on its task notification.
- Each `nemaXXTask` blocks until `driversTask` releases its binary semaphore, then steps the corresponding NEMA driver under the protection of its mutex.

### 2. Communication Mechanism
Inter-task communication uses **two queues**, **four binary semaphores**, **four mutexes**, and **one task-notification handle**, all declared in [sharedData.hpp](lib/halMicro/halRTOS/sharedData/sharedData.hpp) and defined in [appManager.cpp](lib/halMicro/halRTOS/appManager/appManager.cpp):

- `commandQueue` (16 × `RosCommand`): ROS → Drivers
- `statusQueue`  (16 × `DriverStatus`): Drivers → ROS
- `servoTaskHandle`: notification target used by `driversTask` to wake `servoTask`
- `semNemaEX/ES/BA/AX`: binary semaphores fired by `driversTask` to wake each NEMA task
- `mutexNemaEX/ES/BA/AX`: mutexes guarding access to each `NEMAgen` object

Definitions from [sharedData.hpp](lib/halMicro/halRTOS/sharedData/sharedData.hpp):

```cpp
enum class CmdType : uint8_t {
    LED_SET,             // bool
    SERVOdisp_MOVE,      // uint8 ángulo
    SERVOcube_MOVE,
    // RoboClaw
    RC_STOP,             // uint8: 0=ambos, 1=mtr1, 2=mtr2
    RC_VELMTR1,          // uint8 0-127
    RC_VELMTR2,
    RC_MoveMTR1,         // bool dirección
    RC_MoveMTR2,
    // Puente H (bomba)
    H_mtrMOVE,           // uint8: 0=stop, 1=horario, 2=antihorario
    H_mtrSetPWM,         // int16
    // Neo LED
    NEO_LED_basic,       // uint8 (paleta)
    NEO_LED_brillo,      // uint8 brillo
    STOPall,             // paro general
    // NEMA
    NEMA_EX_MOVE,
    NEMA_ES_MOVE,
    NEMA_BA_MOVE,
    NEMA_AX_MOVE,
    NEMA_STOP,           // bool/uint8: 0=EX, 1=ES, 2=BA, 3=AX
    UNITARY_MODE,        // bool: arma bndSignal_UM → RosConnection cambia de modo
};

struct NemaMSGS {
    uint32_t pasos;
    bool     direccion;
};

struct RosCommand {
    CmdType type;
    union {
        bool     boolVal;
        uint8_t  uint8Val;
        int16_t  int16Val;
        uint32_t uint32Val;
        NemaMSGS nemaVal;
    };
};

enum class StatusType : uint8_t {
    COUNTER_TICK,        // pulso para publicar counter (1 s)
    SIGNAL_LIMIT_EX,     // pulso para publicar limitEX (250 ms)
    SIGNAL_LIMIT_ES,     // pulso para publicar limitES (250 ms)
};

struct DriverStatus {
    StatusType type;
    int32_t    value;
};
```

### 3. ROS 2 Node Implementation
The ROS 2 node lives in [rosNode.hpp](lib/ros2/rosNode/rosNode.hpp), with implementation split across `rosNode.cpp`, `rosSetup.cpp`, `publishers.cpp`, `subscribers.cpp`, and `ACTIONS.cpp` (callbacks + publish helpers).

#### Publishers
| Topic     | Type                  | Cadence            |
|-----------|-----------------------|--------------------|
| `counter` | `std_msgs/msg/Int32`  | every 1 s          |
| `limitEX` | `std_msgs/msg/Bool`   | every 250 ms       |
| `limitES` | `std_msgs/msg/Bool`   | every 250 ms       |

#### Subscribers
| Topic            | Type                    | Purpose                                          |
|------------------|-------------------------|--------------------------------------------------|
| `ledCommand`     | `std_msgs/msg/Bool`     | Lab LED on/off                                   |
| `svDispAng`      | `std_msgs/msg/UInt8`    | Dispenser servo target angle (0-180)             |
| `svCubeAng`      | `std_msgs/msg/UInt8`    | Cube servo target angle (0-180)                  |
| `rcStop`         | `std_msgs/msg/UInt8`    | RoboClaw stop (0=both, 1=mtr1, 2=mtr2)           |
| `rcVelMtr1`      | `std_msgs/msg/UInt8`    | RoboClaw motor 1 velocity (0-127)                |
| `rcVelMtr2`      | `std_msgs/msg/UInt8`    | RoboClaw motor 2 velocity (0-127)                |
| `rcMoveMtr1`     | `std_msgs/msg/Bool`     | RoboClaw motor 1 direction                       |
| `rcMoveMtr2`     | `std_msgs/msg/Bool`     | RoboClaw motor 2 direction                       |
| `hmMove`         | `std_msgs/msg/UInt8`    | H-bridge pump (0=stop, 1=fwd, 2=rev)             |
| `hmSpwm10B`      | `std_msgs/msg/Int16`    | H-bridge pump PWM                                |
| `neoLED_21c`     | `std_msgs/msg/UInt8`    | NeoPixel color (palette index)                   |
| `neoLED_brillo`  | `std_msgs/msg/UInt8`    | NeoPixel brightness                              |
| `STOP`           | `std_msgs/msg/Bool`     | Emergency stop all systems                       |
| `nemaEX`         | `my_msgs/msg/NemaCMD`   | NEMA EX move (steps + direction)                 |
| `nemaES`         | `my_msgs/msg/NemaCMD`   | NEMA ES move                                     |
| `nemaBA`         | `my_msgs/msg/NemaCMD`   | NEMA BA move                                     |
| `nemaAX`         | `my_msgs/msg/NemaCMD`   | NEMA AX move                                     |
| `nemaStop`       | `std_msgs/msg/UInt8`    | NEMA stop selector (0=EX, 1=ES, 2=BA, 3=AX)      |
| `unitaryMode`    | `std_msgs/msg/Bool`     | Switch firmware to Serial keyboard mode (no return via ROS) |

> **Namespace:** the node is created in [rosSetup.cpp](lib/ros2/rosNode/rosSetup.cpp) as `rclc_node_init_default(&node, "esp32_node", "labActESP", &support)`, so over-the-wire topics are namespaced (e.g. `/labActESP/counter`). The tables above use the bare topic name as declared in the firmware. The executor is sized for **19 subscriptions**.

### 4. Message Definitions
Standard message types used: `std_msgs/msg/Int32`, `std_msgs/msg/Int16`, `std_msgs/msg/UInt8`, `std_msgs/msg/Bool`.

Custom message (defined in `extra_packages/my_msgs`):
- `my_msgs/msg/NemaCMD`
  - `bool direccion`: direction of movement
  - `uint32 pasos`: number of steps

### 5. Data Flow

#### ROS → Drivers
1. micro-ROS agent publishes to a subscribed topic.
2. The matching callback in [ACTIONS.cpp](lib/ros2/rosNode/ACTIONS.cpp) packs a `RosCommand` and pushes it to `commandQueue`.
3. `driversTask::update()` drains `commandQueue` ([driversTask.cpp:13](lib/halMicro/halRTOS/driversTask/driversTask.cpp#L13)) and dispatches by `CmdType`:
   - Direct driver calls for LED, RoboClaw, H-bridge, NeoPixel, and `STOPall`.
   - Servo commands set the target angle and `xTaskNotify(servoTaskHandle, ...)` to wake `servoTask`.
   - NEMA move commands take the matching mutex, update `currentDir`/`totalStep`, then `xSemaphoreGive(semNemaXX)` to unblock the matching NEMA task.
   - `NEMA_STOP` calls `setStopNema(true)` on the targeted motor.
   - `UNITARY_MODE` calls `bndSignal_UM.setSignalBND(boolVal)`. `RosConnection::update()` polls this flag every tick of the `AGENT_CONNECTED` state and transitions to `UNITARY_MODE` when set.

The `nemaEXTask` and `nemaESTask` additionally poll their limit switch (`limitEX.readState()` / `limitES.readState()`) inside the step loop and short-circuit `sigueMoviendo`, stopping the stepper as soon as the end-stop is triggered. `nemaBATask` and `nemaAXTask` do **not** read any limit switch — they only respond to `setStopNema(true)` or completion of `totalStep`.

#### Drivers → ROS
1. `driversTask::update()` runs periodic logic at the end of each tick:
   - Every 1000 ms: pushes `COUNTER_TICK` to `statusQueue`.
   - Every 250 ms: pushes `SIGNAL_LIMIT_EX` and `SIGNAL_LIMIT_ES` to `statusQueue`.
2. `RosConnection::update()` (state `AGENT_CONNECTED`) drains `statusQueue` ([rosConnection.cpp:45](lib/ros2/rosConnection/rosConnection.cpp#L45)) and routes each entry:
   - `COUNTER_TICK` → `RosNode::publishCounter()`
   - `SIGNAL_LIMIT_EX` → `RosNode::pubLimitEX_callback()`
   - `SIGNAL_LIMIT_ES` → `RosNode::pubLimitES_callback()`

### 6. Component Drivers
Hardware drivers live in [lib/drivers/](lib/drivers/). Singleton instances are declared `extern` in [espLayer.hpp](lib/halMicro/espLayer/espLayer.hpp) and are the entry points used by `driversTask`.

| Driver       | Class       | Instance(s)                    | Role                                |
|--------------|-------------|--------------------------------|-------------------------------------|
| `myLED`      | `LEDgen`    | `myLed`                        | Simple GPIO LED (lab indicator)     |
| `LED48`      | `NEOled`    | `neoLED`                       | Onboard WS2812B (status RGB)        |
| `myServo`    | `SERVOgen`  | `servoDisp`, `servoCube`       | Smooth servo motion via `servoTask` |
| `myRoboClaw` | `EXCAgen`   | `exca`                         | Worm + auger DC motors              |
| `myMtrH`     | `L298Ngen`  | `bomba`                        | Peristaltic pump (H-bridge)         |
| `myNema`     | `NEMAgen`   | `nemaEX/ES/BA/AX`              | Stepper motors (excavation, etc.)   |
| `myLimit`    | `LIMITgen`  | `limitEX`, `limitES`           | Limit switches (excavation/spectro) |
| `myPWM`      | -           | -                              | PWM utility used by servos          |
| `myTimer`    | `Tempo`     | (used inside classes)          | Periodic timing helper              |
| `signalMode` | `SIGNALgen` | `bndSignal_UM`                 | Boolean flag — bridge from ROS to mode switch |

### 7. Connection Management & Mode Switch
[rosConnection.cpp](lib/ros2/rosConnection/rosConnection.cpp) manages the micro-ROS connection lifecycle through **five** states, with the onboard NeoPixel reflecting state:

- **WAITING_AGENT** (orange): pings agent every ~500 ms.
- **AGENT_AVAILABLE** (pink): tries `createEntities()`; on success → CONNECTED + green, on failure → DISCONNECTED.
- **AGENT_CONNECTED** (green, then off): spins ROS executor, drains `statusQueue`, and pings agent every ~50 ms. Also checks `bndSignal_UM.getSignalBND()` each tick — if `true`, transitions to **UNITARY_MODE**.
- **AGENT_DISCONNECTED** (red): destroys entities, re-inits the serial transport, returns to WAITING_AGENT.
- **UNITARY_MODE** (gris medio → azulCielo, then off): on entry tears down micro-ROS entities, re-opens `Serial`, then in steady state delegates each keypress to `UNITYgen appUM.update()` (defined in [unitaryMode.cpp](lib/unitaryLayer/unitaryMode/unitaryMode.cpp)). Has **no ROS path back** — the user presses `R` in the serial terminal to call `ESP.restart()` and reboot into micro-ROS mode.

### 7b. Unitary (Serial) Mode

When in `UNITARY_MODE`, the firmware exposes a keyboard-driven control surface. Highlights of [`UNITYgen::genSwitch()`](lib/unitaryLayer/unitaryMode/unitaryMode.cpp):

| Key(s)        | Effect                                                              |
|---------------|---------------------------------------------------------------------|
| `R`           | `ESP.restart()` — return to micro-ROS mode                          |
| `S`           | Emergency stop (mirrors `STOPall`)                                  |
| `Tab` (`9`)   | Show menu via `MENUgen::menuOption()`                               |
| `Z` / `X`     | Enter servo sub-loop for `servoDisp` / `servoCube` (digits 0–9 → angles 0°–180°, `S` exits) |
| `q`/`e`,`a`/`d` | RoboClaw `moveMTR1/2` direction toggles                           |
| `f`           | RoboClaw both-motor stop                                            |
| `r`           | Toggle which RoboClaw motor `w`/`s` adjusts (gusano ↔ broca)        |
| `w` / `s`     | ±5 velocity to selected RoboClaw motor                              |
| `1`–`5`       | Pump (bomba): `1` PWM-, `2` moveL, `3` moveR, `4` PWM+, `5` stop    |
| `n`           | Cycle selected NEMA (`0=EX,1=ES,2=BA,3=AX`)                         |
| `b`           | Toggle edit target: pasos vs tiempo                                 |
| `c` / `v`     | `intervalo` -/+ (size of per-key adjustment)                        |
| `z` / `x`     | -/+ apply `intervalo` to the selected NEMA's pasos *or* retraso     |
| `j` / `k`     | Move the selected NEMA by its configured pasos/retraso (antihorario / horario) |

Per-NEMA runtime config (pasos, retraso, direccion) is owned by four `INFO_NEMA` instances inside `UNITYgen` — see [configNEMA.hpp](lib/unitaryLayer/configNEMA/configNEMA.hpp). These are independent from the micro-ROS-mode parameters carried by `NemaCMD` messages.

### 8. Initialization Sequence
1. `setup()` in [main.cpp](src/main.cpp) calls `AppManager::start()`.
2. `AppManager::start()` ([appManager.cpp:19-24](lib/halMicro/halRTOS/appManager/appManager.cpp#L19-L24)):
   1. `neoLED.begin()` — bring up status LED before anything else.
   2. `createQueues()` — allocate `commandQueue` and `statusQueue`.
   3. `createSemaphores()` — allocate the four NEMA binary semaphores and four mutexes.
   4. `launchTasks()` — pin all seven tasks to their cores.
3. `rosTask` runs `RosConnection::init()` then loops `update()` every 10 ms.
4. `driversTask` runs `DriversTask::init()` then loops `update()` every 10 ms.
5. `servoTask` and the four NEMA tasks block on their respective sync primitives until awakened.
6. `loop()` calls `AppManager::idle()` which yields with `vTaskDelay(portMAX_DELAY)`.

## Key Files Summary

### Entry Points
- [src/main.cpp](src/main.cpp): minimal entry point that starts the AppManager.
- [lib/halMicro/halRTOS/appManager/appManager.cpp](lib/halMicro/halRTOS/appManager/appManager.cpp): queues, semaphores, mutexes, and the seven tasks.

### ROS 2 Infrastructure
- [lib/ros2/rosNode/rosNode.hpp](lib/ros2/rosNode/rosNode.hpp) / `rosNode.cpp`: node entity management.
- [lib/ros2/rosNode/rosSetup.cpp](lib/ros2/rosNode/rosSetup.cpp): support / node / executor init.
- [lib/ros2/rosNode/publishers.cpp](lib/ros2/rosNode/publishers.cpp): publisher init / fini.
- [lib/ros2/rosNode/subscribers.cpp](lib/ros2/rosNode/subscribers.cpp): subscriber init / fini.
- [lib/ros2/rosNode/ACTIONS.cpp](lib/ros2/rosNode/ACTIONS.cpp): callbacks and publish helpers.
- [lib/ros2/rosConnection/rosConnection.cpp](lib/ros2/rosConnection/rosConnection.cpp): connection state machine.

### System Infrastructure
- [lib/halMicro/halRTOS/sharedData/sharedData.hpp](lib/halMicro/halRTOS/sharedData/sharedData.hpp): inter-task types and global handles.
- [lib/halMicro/halRTOS/driversTask/driversTask.cpp](lib/halMicro/halRTOS/driversTask/driversTask.cpp): command dispatch and periodic status emission.
- [lib/halMicro/espLayer/espLayer.hpp](lib/halMicro/espLayer/espLayer.hpp): driver instance externs and `myESPinfo()`.
- [lib/halMicro/espLayer/espLayer.cpp](lib/halMicro/espLayer/espLayer.cpp): driver instance pin assignments (RoboClaw, servos, NEMAs, LEDs, limit switches, `bndSignal_UM`).

### Unitary Mode
- [lib/unitaryLayer/signalMode/signalMode.hpp](lib/unitaryLayer/signalMode/signalMode.hpp): `SIGNALgen` — bool flag (`bndSignal_UM`) read by the connection state machine.
- [lib/unitaryLayer/unitaryMode/unitaryMode.cpp](lib/unitaryLayer/unitaryMode/unitaryMode.cpp): `UNITYgen` — keyboard-driven actuator control.
- [lib/unitaryLayer/unitaryMode/menu/menu.cpp](lib/unitaryLayer/unitaryMode/menu/menu.cpp): `MENUgen` — Tab-key submenus.
- [lib/unitaryLayer/configNEMA/configNEMA.hpp](lib/unitaryLayer/configNEMA/configNEMA.hpp): per-NEMA runtime parameters used in Serial mode.

## Data Flow Summary

```
ROS 2 Agent
     ↓ (ROS 2 Topics)
Subscribers (subscribers.cpp)
     ↓ (callbacks)
ACTIONS.cpp  ──►  commandQueue
                       ↓
                driversTask::update()
                  ├─► direct driver call (myLed, exca, bomba, neoLED, ...)
                  ├─► xTaskNotify(servoTaskHandle) ──► servoTask ──► servoDisp/servoCube
                  └─► xSemaphoreGive(semNemaXX)    ──► nemaXXTask  ──► nemaXX driver
                       ↓ (periodic)
                  statusQueue (COUNTER_TICK / SIGNAL_LIMIT_EX / SIGNAL_LIMIT_ES)
                       ↓
                rosConnection::update()
                       ↓
                Publishers (counter, limitEX, limitES)
                       ↓
                ROS 2 Agent
```

## Extensibility
To add a new actuator or topic:
1. Declare its publisher/subscriber in [rosNode.hpp](lib/ros2/rosNode/rosNode.hpp).
2. Initialize/finalize it in `publishers.cpp` / `subscribers.cpp`.
3. Implement the callback (and any publish helper) in `ACTIONS.cpp`.
4. Add a new `CmdType` (and union field if needed) in [sharedData.hpp](lib/halMicro/halRTOS/sharedData/sharedData.hpp).
5. Handle the new command in the `switch` inside `DriversTask::update()`.
6. If the action is long-running, create a dedicated task + sync primitive in `AppManager` (mirror the NEMA / servo pattern).
7. If you add a new subscriber, bump the executor handle count in `rclc_executor_init(...)` ([rosSetup.cpp](lib/ros2/rosNode/rosSetup.cpp) — currently `19`) and add an `rclc_executor_add_subscription` block.

## Dependencies
- micro-ROS PlatformIO package (`micro_ros_platformio`)
- `my_msgs` ROS package (in `extra_packages/`)
- RoboClaw Arduino library
- Adafruit NeoPixel library
- FreeRTOS (via ESP32 Arduino framework)
