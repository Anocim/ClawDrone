# f550_control

Python ROS 2 nodes that command the F550 in offboard mode. This package
publishes PX4 commands; it does not depend on the `f550_vision` or
`f550_monitor` packages, but `ball_retriever_node` consumes the
`vision_msgs/Detection2DArray` and `CameraInfo` topics that `f550_vision`
publishes. Interfaces come from the vendored `px4_msgs`.

Since the bringup update, the three nodes form a single arbitration system:
`safety_node` owns the keyboard and the active mode, while the two control nodes
publish to `/fmu/in/...` only when selected. See the
[`f550_bringup` README](../f550_bringup/README.md) for the launch-level view.

## Nodes

| Executable | Node name | Behaviour |
|---|---|---|
| `safety_node` | `safety_node` | Owns the terminal keyboard, arbitrates `offboard` / `ball_retriever` / `emergency` / `emergency_hold`, forwards flight keys and publishes the mode and transition log |
| `offboard_node` | `offboard_hybrid_control` | Publishes OFFBOARD mode and position setpoints at 10 Hz. Requests OFFBOARD and arms in `offboard`; freezes at a captured position in `emergency_hold`; stays silent otherwise |
| `ball_retriever_node` | `ball_retriever_node` | Vision-guided mission under **velocity control** (max 20 cm/s): climbs to a search height, centres over the closest detected ball, descends vertically, carries it to the drop-off, returns and lands. No ball coordinates; the node never blocks on `input()` |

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
| Publish (active controller) | `/fmu/in/offboard_control_mode` | `px4_msgs/msg/OffboardControlMode` (`ball_retriever`: velocity only) |
| Publish (active controller) | `/fmu/in/trajectory_setpoint` | `px4_msgs/msg/TrajectorySetpoint` (`ball_retriever`: velocity, position NaN) |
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
| Subscribe (mission) | `/camera_down/detections` | `vision_msgs/msg/Detection2DArray` |
| Subscribe (mission) | `/camera_down/camera_info` | `sensor_msgs/msg/CameraInfo` (sensor QoS) |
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
| `max_speed` | double | `0.20` | Speed limit (m/s) on the 3D velocity vector; values above 0.20 are clamped |
| `search_height` | double | `1.5` | Height where the closest ball is looked for (m) |
| `grab_height` | double | `0.35` | Camera height above the ball where the descent stops (m) |
| `transit_height` | double | `2.0` | Height used to carry the ball (m) |
| `drop_x`, `drop_y` | double | `0.0` | Drop-off position in Gazebo world ENU coordinates |
| `drop_height` | double | `1.2` | Drop-off height above the ground (m, positive up) |
| `ball_diameter` | double | `0.066` | Real ball diameter (m) used to estimate height |
| `ground_height` | double | `0.2` | Camera height above the ground when landed (m); seeds the estimate |
| `height_source` | string | `vision` | `vision` (ball size) or `px4` (local position, for validation) |
| `camera_right_sign`, `camera_forward_sign` | double | `1.0` | Set to `-1.0` if the image axes are mirrored for your camera mounting |
| `detections_topic`, `camera_info_topic` | string | `/camera_down/...` | Input topics |

`offboard_node` has no parameters. Speeds, tolerances and the 0.5 m keyboard
step are class constants.

Gazebo uses ENU (X east, Y north) while PX4 setpoints use NED (X north, Y east).
`ball_retriever_node` swaps X and Y internally for the drop-off. Its velocity
setpoints are NED (positive `vz` is down) and every height parameter is a
positive-up distance in metres. See the
[world coordinate conventions](../../../px4-f550-gz/worlds/README.md#coordinate-frames).

## Vision-guided velocity mission

All logic lives in the ROS-free module `f550_control/ball_approach.py`
(`PickupPlanner`); the node only wires topics and PX4 messages.

| State | Behaviour |
|---|---|
| `TAKEOFF` | Climb vertically to `search_height` |
| `SEARCH` | Hover at `search_height` until a ball is detected, then lock the closest one (nearest to the image centre) |
| `ALIGN_DESCEND` | Horizontal P-control on the ball offset; descends only while the error is below 5 cm (hysteresis: stops again above 12 cm) until `grab_height` |
| `GRAB` | 5 s pause (no gripper feedback) |
| `GOTO_DROP` / `DESCEND_DROP` / `DROP` | Climb to `transit_height`, fly to the drop-off, descend to `drop_height`, 5 s pause |
| `RTL` / `LANDING` | Climb, fly back to the origin, then request PX4 `NAV_LAND` |

If the locked ball is lost for more than 1 s the planner returns to `SEARCH`.

**Speed limit.** Every setpoint is clamped to 0.20 m/s as the norm of the 3D
vector (so a diagonal move is slower per axis) and acceleration limited to
0.4 m/s². `max_speed` can only lower the limit.

**Height without a reference.** The camera-to-ball distance is
`height = fx * ball_diameter / bbox_diameter_px`, using `fx` from `CameraInfo`
(or the `mono_cam` defaults, 1280x960 and 1.74 rad, until it arrives). It is
blended with dead reckoning of the commanded climb rate (gain 0.3, isolated
outliers rejected). After the grab only dead reckoning is used, because the
held ball sits at a fixed distance from the camera. `height_source:=px4` swaps
in PX4's local position so the vision estimate can be compared with it; the
node logs both once per second.

**Ball offset.** Pixel offsets are scaled by the estimated height, rotated by
the vehicle heading into NED, and corrected for the distance flown since the
frame was captured. The camera is assumed to have the top of the image toward
the nose; use `camera_forward_sign` / `camera_right_sign` if not.

## Build and run

Recommended: use the one-command launcher, which builds, sources and starts all
three nodes with the correct parameters:

```bash
# From f550_ws/, with PX4 and MicroXRCEAgent already running:
scripts/run_bringup.sh --variant f550

# Start directly in the autonomous mission (needs the camera variant and detector):
scripts/run_bringup.sh --variant f550_mono_cam_down --initial-mode ball_retriever \
  --detector --model "$PWD/models/best.pt" \
  drop_x:=5.0 drop_y:=1.0 drop_height:=1.2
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
`test_ball_approach.py` covers the height formula, image-to-NED mapping, target
selection, speed limiting and closed-loop runs of the planner against a
simulated camera and vehicle (including the 20 cm/s ceiling).

## Notes and limitations

- Control nodes stay silent until safety publishes a mode. Running
  `offboard_node` alone no longer arms the vehicle; use the bringup launch.
- `ball_retriever_node` needs the detector (`--detector`) and a camera variant.
  Without detections it climbs to `search_height` and hovers there.
- Pickup and drop-off are still timed 5 s pauses; neither is confirmed by a
  sensor because the gripper is not simulated.
- Returning to `ball_retriever` after a takeover restarts the mission. It climbs
  to `search_height` over the current position and searches again.
- `emergency_hold` reuses `offboard_node` deliberately as a temporary holder.
  It relies on the latest local-position estimate.
- The Joy hook only converts stick/button activity into manual takeover. It
  does not map axes to setpoints yet.
