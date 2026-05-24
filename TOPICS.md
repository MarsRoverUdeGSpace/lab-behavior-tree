# Mars Rover 2026 - ROS 2 Topics Reference

This document describes every micro-ROS topic exposed by the firmware: name, message type, direction, payload semantics, and the driver behavior triggered. The node is created in [rosNode.cpp](lib/ros2/rosNode/rosNode.cpp); topic init lives in [subscribers.cpp](lib/ros2/rosNode/subscribers.cpp) and [publishers.cpp](lib/ros2/rosNode/publishers.cpp); callbacks and publish helpers live in [ACTIONS.cpp](lib/ros2/rosNode/ACTIONS.cpp).

## Quick Reference

### Publishers (firmware → agent)
| Topic     | Type                  | Cadence  | Source                          |
|-----------|-----------------------|----------|---------------------------------|
| `counter` | `std_msgs/msg/Int32`  | 1000 ms  | Internal tick (sanity / heartbeat) |
| `limitEX` | `std_msgs/msg/Bool`   | 250 ms   | `limitEX.readState()` (excavation limit switch) |
| `limitES` | `std_msgs/msg/Bool`   | 250 ms   | `limitES.readState()` (spectrophotometer limit switch) |

### Subscribers (agent → firmware)
| Topic           | Type                  | Driver target           |
|-----------------|-----------------------|-------------------------|
| `ledCommand`    | `std_msgs/msg/Bool`   | `myLed`                 |
| `svDispAng`     | `std_msgs/msg/UInt8`  | `servoDisp`             |
| `svCubeAng`     | `std_msgs/msg/UInt8`  | `servoCube`             |
| `rcStop`        | `std_msgs/msg/UInt8`  | `exca` (RoboClaw)       |
| `rcVelMtr1`     | `std_msgs/msg/UInt8`  | `exca` motor 1 vel      |
| `rcVelMtr2`     | `std_msgs/msg/UInt8`  | `exca` motor 2 vel      |
| `rcMoveMtr1`    | `std_msgs/msg/Bool`   | `exca` motor 1 dir      |
| `rcMoveMtr2`    | `std_msgs/msg/Bool`   | `exca` motor 2 dir      |
| `hmMove`        | `std_msgs/msg/UInt8`  | `bomba` (H-bridge)      |
| `hmSpwm10B`     | `std_msgs/msg/Int16`  | `bomba` PWM             |
| `neoLED_21c`    | `std_msgs/msg/UInt8`  | `neoLED` color palette  |
| `neoLED_brillo` | `std_msgs/msg/UInt8`  | `neoLED` brightness     |
| `STOP`          | `std_msgs/msg/Bool`   | All actuators (paro)    |
| `nemaEX`        | `my_msgs/msg/NemaCMD` | `nemaEX` (excavación)   |
| `nemaES`        | `my_msgs/msg/NemaCMD` | `nemaES` (espectro)     |
| `nemaBA`        | `my_msgs/msg/NemaCMD` | `nemaBA` (bandeja)      |
| `nemaAX`        | `my_msgs/msg/NemaCMD` | `nemaAX` (auxiliar)     |
| `nemaStop`      | `std_msgs/msg/UInt8`  | NEMA stop selector      |
| `unitaryMode`   | `std_msgs/msg/Bool`   | `bndSignal_UM` flag → switches firmware to Serial keyboard mode |

---

## Custom Message: `my_msgs/msg/NemaCMD`
Defined in `extra_packages/my_msgs`.
```
bool   direccion   # rotation direction (driver-defined CW/CCW)
uint32 pasos       # number of steps to perform
```

---

## Publishers — detailed

### `/counter` — `std_msgs/msg/Int32`
- **Cadence:** every 1000 ms (driven by `lastSecTick` in [driversTask.cpp:185-192](lib/halMicro/halRTOS/driversTask/driversTask.cpp#L185-L192)).
- **Payload:** monotonically incrementing counter (`counter_msg.data++`). Resets only on micro-ROS entity recreation (i.e. agent reconnection).
- **Use:** heartbeat / liveness signal for the agent.

### `/limitEX` — `std_msgs/msg/Bool`
- **Cadence:** every 250 ms.
- **Payload:** `limitEX.readState()` — `true` when the excavation end-stop is engaged.
- **Source:** `LIMITgen limitEX` in [espLayer.hpp](lib/halMicro/espLayer/espLayer.hpp).

### `/limitES` — `std_msgs/msg/Bool`
- **Cadence:** every 250 ms.
- **Payload:** `limitES.readState()` — `true` when the spectrophotometer end-stop is engaged.

---

## Subscribers — detailed

### Lab LED

#### `/ledCommand` — `std_msgs/msg/Bool`
- **Effect:** `myLed.setState(data)` — turns the lab GPIO LED on (`true`) or off (`false`).
- **Path:** `subLED_callback` → `CmdType::LED_SET` → `driversTask`.

### Servos (dispenser + cube)

Servos run smooth motion via a dedicated `servoTask`. A new command updates the target and notifies the task; the task sweeps to target and then blocks again.

#### `/svDispAng` — `std_msgs/msg/UInt8`
- **Range:** 0–180 (degrees).
- **Effect:** `servoDisp.setTargetAngle(data, 360.0f)` (constant-speed sweep), then `xTaskNotify(servoTaskHandle, ...)`.

#### `/svCubeAng` — `std_msgs/msg/UInt8`
- **Range:** 0–180 (degrees).
- **Effect:** `servoCube.setTargetAngle(data, 270.0f)` (ease-out sweep), then notifies the servo task.

### RoboClaw (excavator: worm + auger)

The `EXCAgen exca` instance wraps a RoboClaw controlling two DC motors.

#### `/rcStop` — `std_msgs/msg/UInt8`
- **Values:**
  - `0` → `exca.stop()` (both motors)
  - `1` → `exca.stopMTR1()`
  - `2` → `exca.stopMTR2()`
  - other → falls back to `exca.stop()`
- **Note:** the value is the *selector*, not a flag. Sending any value here stops something.

#### `/rcVelMtr1` — `std_msgs/msg/UInt8`
- **Range:** 0–127 (RoboClaw signed-magnitude velocity).
- **Effect:** `exca.setVel1(data)`.

#### `/rcVelMtr2` — `std_msgs/msg/UInt8`
- **Range:** 0–127.
- **Effect:** `exca.setVel2(data)`.

#### `/rcMoveMtr1` — `std_msgs/msg/Bool`
- **Effect:** `exca.moveMTR1(data)` — direction flag for motor 1.

#### `/rcMoveMtr2` — `std_msgs/msg/Bool`
- **Effect:** `exca.moveMTR2(data)` — direction flag for motor 2.

### H-bridge (peristaltic pump)

`L298Ngen bomba` drives the cleaning pump.

#### `/hmMove` — `std_msgs/msg/UInt8`
- **Values:**
  - `0` → `bomba.stop()`
  - `1` → `bomba.moveR()` (clockwise)
  - `2` → `bomba.moveL()` (counter-clockwise)
  - other → falls back to `bomba.stop()`.

#### `/hmSpwm10B` — `std_msgs/msg/Int16`
- **Range:** signed 16-bit PWM value (the suffix `10B` reflects the underlying 10-bit PWM resolution).
- **Effect:** `bomba.setPWM(data)`.

### NeoPixel (status RGB on pin 48)

#### `/neoLED_21c` — `std_msgs/msg/UInt8`
- **Effect:** sets a preset color from a 21-color palette.
- **Palette** (from [driversTask.cpp:79-110](lib/halMicro/halRTOS/driversTask/driversTask.cpp#L79-L110)):

  | Value | Color           | Group       |
  |-------|-----------------|-------------|
  | 0     | off             | -           |
  | 1     | rojo            | primario    |
  | 2     | verde           | primario    |
  | 3     | azul            | primario    |
  | 4     | amarillo        | secundario  |
  | 5     | magenta         | secundario  |
  | 6     | cian            | secundario  |
  | 7     | naranja         | terciario   |
  | 8     | rosa            | terciario   |
  | 9     | verdeLima       | terciario   |
  | 10    | verdeMenta      | terciario   |
  | 11    | violeta         | terciario   |
  | 12    | azulCielo       | terciario   |
  | 13    | grisOscuro      | complemento |
  | 14    | grisMedio       | complemento |
  | 15    | grisClaro       | complemento |
  | 16    | rojoClaro       | complemento |
  | 17    | rojoIntenso     | complemento |
  | 18    | verdeClaro      | complemento |
  | 19    | verdeIntenso    | complemento |
  | 20    | azulClaro       | complemento |
  | 21    | azulIntenso     | complemento |
  | 100   | blanco          | -           |
  | other | off             | -           |

- **Note:** `rosConnection` also drives this LED to signal connection state (orange = waiting, pink = available, green = connected, red = disconnected). Application color commands compete with those status colors.

#### `/neoLED_brillo` — `std_msgs/msg/UInt8`
- **Effect:** `neoLED.setBrillo(data)` — brightness (0–255 typical).

### General / Emergency

#### `/STOP` — `std_msgs/msg/Bool`
- **Effect (any value, including `false`):** runs the full `STOPall` block:
  - `exca.stop()`
  - `bomba.stop()`
  - `neoLED.LEDoff()`
  - `myLed.LEDoff()`
  - `nemaEX/ES/BA/AX.setStopNema(true)`
- **Note:** the bool payload is currently ignored — the dispatch only checks `CmdType::STOPall`. Sending the message at all triggers the stop.

### NEMA stepper motors

Each NEMA motor has its own FreeRTOS task. A move command updates the target steps + direction under a mutex and releases a binary semaphore that wakes the task; the task drives the steps and self-disables on completion or stop.

The four motors share an identical interface:

#### `/nemaEX` — `my_msgs/msg/NemaCMD` — excavation
#### `/nemaES` — `my_msgs/msg/NemaCMD` — spectrophotometer
#### `/nemaBA` — `my_msgs/msg/NemaCMD` — tray (bandeja)
#### `/nemaAX` — `my_msgs/msg/NemaCMD` — auxiliary

- **Payload:**
  - `direccion` (bool) — direction the driver maps to CW/CCW.
  - `pasos` (uint32) — number of steps to execute.
- **Effect:** under `mutexNemaXX`, sets `currentDir` and `totalStep`, then `xSemaphoreGive(semNemaXX)` releases the corresponding NEMA task.

#### `/nemaStop` — `std_msgs/msg/UInt8`
- **Values:** select which NEMA motor to stop.
  - `0` → `nemaEX.setStopNema(true)`
  - `1` → `nemaES.setStopNema(true)`
  - `2` → `nemaBA.setStopNema(true)`
  - `3` → `nemaAX.setStopNema(true)`
  - other → no-op
- **Note:** the dispatch in [driversTask.cpp:163-180](lib/halMicro/halRTOS/driversTask/driversTask.cpp#L163-L180) reads the value through the `boolVal` field of the union; this works because the union shares storage with `uint8Val` and the values 0–3 fit in a single byte. To stop **all** NEMAs at once use `/STOP`.

### Mode switch (micro-ROS ↔ Serial)

#### `/unitaryMode` — `std_msgs/msg/Bool`
- **Effect:** `bndSignal_UM.setSignalBND(data)` in [driversTask.cpp:181-184](lib/halMicro/halRTOS/driversTask/driversTask.cpp#L181-L184).
- **Path:** `subUnitaryMode_callback` → `CmdType::UNITARY_MODE` → `driversTask` → `SIGNALgen bndSignal_UM`.
- **Consumer:** `RosConnection::update()` in state `AGENT_CONNECTED` checks `bndSignal_UM.getSignalBND()`; when `true` it transitions to the `UNITARY_MODE` state ([rosConnection.cpp:57-96](lib/ros2/rosConnection/rosConnection.cpp#L57-L96)), destroys all micro-ROS entities, and hands the loop over to `UNITYgen appUM.update()` — a Serial-only keyboard control mode handled by [unitaryMode.cpp](lib/unitaryLayer/unitaryMode/unitaryMode.cpp).
- **Recovery:** inside `UNITARY_MODE`, pressing the `R` key calls `ESP.restart()` to come back up in micro-ROS mode (there is no ROS-side path back — entities have been freed).
- **Status LED while in mode:** initial `grisMedio` → `azulCielo` flash, then off.

---

## Topic → Internal command mapping

For reference, the routing through `commandQueue` (RosCommand `CmdType` enum):

| Topic            | `CmdType`          | Union field used    |
|------------------|--------------------|---------------------|
| `ledCommand`     | `LED_SET`          | `boolVal`           |
| `svDispAng`      | `SERVOdisp_MOVE`   | `uint8Val`          |
| `svCubeAng`      | `SERVOcube_MOVE`   | `uint8Val`          |
| `rcStop`         | `RC_STOP`          | `uint8Val`          |
| `rcVelMtr1`      | `RC_VELMTR1`       | `uint8Val`          |
| `rcVelMtr2`      | `RC_VELMTR2`       | `uint8Val`          |
| `rcMoveMtr1`     | `RC_MoveMTR1`      | `boolVal`           |
| `rcMoveMtr2`     | `RC_MoveMTR2`      | `boolVal`           |
| `hmMove`         | `H_mtrMOVE`        | `uint8Val`          |
| `hmSpwm10B`      | `H_mtrSetPWM`      | `int16Val`          |
| `neoLED_21c`     | `NEO_LED_basic`    | `uint8Val`          |
| `neoLED_brillo`  | `NEO_LED_brillo`   | `uint8Val`          |
| `STOP`           | `STOPall`          | `boolVal` (unused)  |
| `nemaEX`         | `NEMA_EX_MOVE`     | `nemaVal`           |
| `nemaES`         | `NEMA_ES_MOVE`     | `nemaVal`           |
| `nemaBA`         | `NEMA_BA_MOVE`     | `nemaVal`           |
| `nemaAX`         | `NEMA_AX_MOVE`     | `nemaVal`           |
| `nemaStop`       | `NEMA_STOP`        | `uint8Val` (read as `boolVal` in dispatch) |
| `unitaryMode`    | `UNITARY_MODE`     | `boolVal`           |

| Status (Drivers → ROS) | `StatusType`         | Publisher        |
|------------------------|----------------------|------------------|
| 1 s tick               | `COUNTER_TICK`       | `counter`        |
| 250 ms tick            | `SIGNAL_LIMIT_EX`    | `limitEX`        |
| 250 ms tick            | `SIGNAL_LIMIT_ES`    | `limitES`        |

---

## Quick `ros2` cheatsheet

Once `micro_ros_agent` is running and connected:

```bash
# Turn the lab LED on
ros2 topic pub --once /ledCommand std_msgs/msg/Bool "{data: true}"

# Move the dispenser servo to 90°
ros2 topic pub --once /svDispAng std_msgs/msg/UInt8 "{data: 90}"

# Stop both RoboClaw motors
ros2 topic pub --once /rcStop std_msgs/msg/UInt8 "{data: 0}"

# Pump forward at 512/1023 PWM
ros2 topic pub --once /hmMove   std_msgs/msg/UInt8 "{data: 1}"
ros2 topic pub --once /hmSpwm10B std_msgs/msg/Int16 "{data: 512}"

# Set NeoPixel to green and 50% brightness
ros2 topic pub --once /neoLED_21c    std_msgs/msg/UInt8 "{data: 2}"
ros2 topic pub --once /neoLED_brillo std_msgs/msg/UInt8 "{data: 128}"

# Move NEMA EX 1000 steps in one direction
ros2 topic pub --once /nemaEX my_msgs/msg/NemaCMD "{direccion: true, pasos: 1000}"

# Stop only NEMA ES
ros2 topic pub --once /nemaStop std_msgs/msg/UInt8 "{data: 1}"

# Emergency stop everything
ros2 topic pub --once /STOP std_msgs/msg/Bool "{data: true}"

# Switch firmware to Serial (unitary) mode — tears down micro-ROS entities.
# To return, press 'R' on the serial terminal (which calls ESP.restart()).
ros2 topic pub --once /unitaryMode std_msgs/msg/Bool "{data: true}"

# Watch a publisher
ros2 topic echo /counter
ros2 topic echo /limitEX
```
