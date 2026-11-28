# f550_control

Python ROS 2 nodes that command the F550 in offboard mode. This package
publishes PX4 commands; it does not depend on `f550_vision` or `f550_monitor`.
Interfaces come from the vendored `px4_msgs`.

Since the bringup update, the three nodes form a single arbitration system:
`safety_node` owns the keyboard and the active mode, while the two control nodes
publish to `/fmu/in/...` only when selected. See the
[`f550_bringup` README](../f550_bringup/README.md) for the launch-level view.

## Nodes

| Executable | Node name | Behaviour |
|---|---|---|
| `safety_node` | `safety_node` | Owns the terminal keyboard, arbitrates `offboard` / `ball_retriever` / `emergency` / `emergency_hold`, forwards flight keys and publishes the mode and transition log |
| `offboard_node` | `offboard_hybrid_control` | Publishes OFFBOARD mode and position setpoints at 10 Hz. Requests OFFBOARD and arms in `offboard`; freezes at a captured position in `emergency_hold`; stays silent otherwise |
| `ball_retriever_node` | `ball_retriever_node` | Timed mission: climbs to transit altitude, flies to ball and drop-off coordinates, lands and disarms. Coordinates come from ROS parameters; the node never blocks on `input()` |

## Control states and keyboard

The state machine lives in the pure module `f550_control/control_mode.py`
(`ControlArbiter`). It has no ROS dependency, so its transitions are unit-tested
without PX4 or Gazebo.

| State | Active publisher | PX4 action from safety |
|---|---|---|
| `offboard` | `offboard_node` | None; offboard requests OFFBOARD and arms |
| `ball_retriever` | `ball_retriever_node` | None; the mission requests OFFBOARD and arms |
| `emergency` | none | `VEHICLE_CMD_DO_SET_MODE` → POSCTL (`param1=1.0`, `param2=3.0`) |
| `emergency_hold` | `offboard_node` | None; setpoint is the last valid `/fmu/out/vehicle_local_position` |

ROS 2 launch does not pass the parent terminal to child processes, so the
safety node opens `/dev/tty` explicitly. The keys therefore work inside
`ros2 launch` whenever a controlling terminal exists.

The safety node handles these keys:

| Key | Action |
|---|---|
| `m` | Toggle `offboard` ↔ `ball_retriever`; from an emergency state, go back to `offboard` |
| `e` | Emergency: silence both controllers and send POSCTL to PX4 |
| `h` | Hold: capture the current position and keep the vehicle there with `offboard_node` |
| Arrow keys / `w` / `s` | One 0.5 m step; in `ball_retriever` they first force takeover to `offboard` |
| `c` | Prompt for exact `X Y Z` and send it as an offboard target |
| `q` | Request launch shutdown |

`e` and `/emergency_override true` are the same emergency path. They do **not**
hover by themselves: POSCTL needs a manual RC source to hold position. Use `h`
for a deterministic position hold.

## Topics

| Direction | Topic | Type |
|---|---|---|
| Publish (active controller) | `/fmu/in/offboard_control_mode` | `px4_msgs/msg/OffboardControlMode` |
| Publish (active controller) | `/fmu/in/trajectory_setpoint` | `px4_msgs/msg/TrajectorySetpoint` |
| Publish (active controller or safety) | `/fmu/in/vehicle_command` | `px4_msgs/msg/VehicleCommand` |
| Publish (safety) | `/clawdrone/control_mode` | `std_msgs/msg/String` (latched) |
| Publish (safety) | `/clawdrone/control_events` | `std_msgs/msg/String` |
| Publish (safety) | `/clawdrone/manual_cmd` | `std_msgs/msg/String` |
| Publish/subscribe (safety) | `/clawdrone/manual_activity` | `std_msgs/msg/Bool` |
| Publish (safety) | `/clawdrone/hold_position` | `std_msgs/msg/Float32MultiArray` (latched) |
| Subscribe (safety) | `/emergency_override` | `std_msgs/msg/Bool` |
| Subscribe (optional, safety) | `joy_topic` | `sensor_msgs/msg/Joy` |
| Subscribe (offboard) | `/clawdrone/control_mode`, `/clawdrone/manual_cmd`, `/clawdrone/hold_position` | see above |
| Subscribe (mission) | `/clawdrone/control_mode` | `std_msgs/msg/String` (latched) |
| Subscribe (mission) | `/fmu/out/vehicle_local_position`, `/fmu/out/vehicle_local_position_v1` | `px4_msgs/msg/VehicleLocalPosition` |
| Subscribe (mission) | `/fmu/out/vehicle_odometry` | `px4_msgs/msg/VehicleOdometry` |
| Subscribe (mission) | `/fmu/out/vehicle_land_detected` | `px4_msgs/msg/VehicleLandDetected` |
| Subscribe (mission) | `/fmu/out/vehicle_status` | `px4_msgs/msg/VehicleStatus` |
| Subscribe (safety) | `/fmu/out/vehicle_local_position` | `px4_msgs/msg/VehicleLocalPosition` |

PX4 telemetry topics use best-effort, volatile, depth-1 QoS. Control mode and
hold position are transient-local so nodes starting late still receive them.

Publish flight tokens on `/clawdrone/manual_cmd` when driving the node from
another process:

```bash
ros2 topic pub /clawdrone/manual_cmd std_msgs/msg/String '{data: "x+"}' --once
ros2 topic pub /clawdrone/manual_activity std_msgs/msg/Bool '{data: true}' --once
```

## Parameters

`safety_node`:

| Parameter | Type | Default | Meaning |
|---|---|---|---|
| `initial_mode` | string | `offboard` | Mode announced at startup |
| `keyboard_enabled` | bool | `true` | Read the terminal keyboard; set `false` for headless launches |
| `joy_topic` | string | `''` | Optional `sensor_msgs/msg/Joy` subscription for future RC takeover |
| `joy_deadzone` | double | `0.2` | Axis threshold that counts as manual input |

`ball_retriever_node`:

| Parameter | Type | Default | Meaning |
|---|---|---|---|
| `ball_x`, `ball_y` | double | `0.0` | Ball position in Gazebo world ENU coordinates |
| `ball_z` | double | `0.0` | Ball height in PX4 NED coordinates |
| `drop_x`, `drop_y` | double | `0.0` | Drop-off position in Gazebo world ENU coordinates |
| `drop_z` | double | `0.0` | Drop-off height in PX4 NED coordinates |

`offboard_node` has no parameters. Speeds, tolerances and the 0.5 m keyboard
step are class constants.

Gazebo uses ENU (X east, Y north) while PX4 setpoints use NED (X north, Y east).
`ball_retriever_node` swaps X and Y internally. Z is always supplied in NED,
where positive values point down. See the
[world coordinate conventions](../../../px4-f550-gz/worlds/README.md#coordinate-frames).

## Build and run

Recommended: use the one-command launcher, which builds, sources and starts all
three nodes with the correct parameters:

```bash
# From f550_ws/, with PX4 and MicroXRCEAgent already running:
scripts/run_bringup.sh --variant f550

# Start directly in the autonomous mission:
scripts/run_bringup.sh --variant f550 \
  --initial-mode ball_retriever \
  ball_x:=2.0 ball_y:=1.0 ball_z:=-0.5 \
  drop_x:=5.0 drop_y:=1.0 drop_z:=-0.5
```

Manual launch is still possible:

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to f550_control
source install/setup.bash

ros2 launch f550_bringup bringup.launch.py control:=true safety:=true
```

The safety node needs an interactive terminal for `m`, `e`, `h` and the flight
keys. With `keyboard:=false` it still listens to `/emergency_override`,
`/clawdrone/manual_activity` and the optional Joy topic. See the
[complete launch example](../../../README.md#manual-alternative-one-terminal-per-process)
for the full external process sequence.

## Tests

```bash
cd f550_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 -m pytest src/f550_control/test/test_control_mode.py -q
colcon test --packages-select f550_control
```

`test_control_mode.py` checks toggling, emergency, hold, automatic manual
takeover, the legacy override trigger and one-publisher-per-state gating.

## Notes and limitations

- Control nodes stay silent until safety publishes a mode. Running
  `offboard_node` alone no longer arms the vehicle; use the bringup launch.
- `ball_retriever_node` does not detect balls and has no gripper feedback:
  pickup and drop-off are timed pauses, and neither is confirmed by a sensor.
- Returning to `ball_retriever` after a takeover restarts the mission. It first
  climbs to `z = -5.0` NED, then flies to the ball coordinates.
- `emergency_hold` reuses `offboard_node` deliberately as a temporary holder.
  It relies on the latest local-position estimate.
- The Joy hook only converts stick/button activity into manual takeover. It
  does not map axes to setpoints yet.
