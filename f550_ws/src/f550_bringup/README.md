# f550_bringup

Parameterized ROS 2 launch files that start the F550 control, safety, telemetry,
camera and optional YOLO detector nodes in one command. PX4 SITL, Gazebo Sim and
MicroXRCE-DDS Agent are **not** started here: launch them first in their own
terminals as described in the [repository README](../../../README.md).

The package answers three questions in one place:

1. Which model variant is running (with or without a downward camera).
2. Which nodes should be active (control, safety, telemetry, viewer, detector).
3. Which control node owns `/fmu/in/...` at any moment.

## Contents

| File | Purpose |
|---|---|
| `launch/bringup.launch.py` | Full parameterized launch; validates combinations and builds the node list |
| `launch/no_camera.launch.py` | Preset for `f550`, `f550_simple` and `f550_patas` |
| `launch/with_camera.launch.py` | Preset for the `*_mono_cam_down` variants |
| `f550_bringup/variants.py` | Variant classification (camera or no camera) |
| `f550_bringup/launch_args.py` | Shared launch argument declarations |
| `test/test_variants.py` | Pure tests for the variant helpers |
| `test/test_lint.py` | Flake8 and PEP 257 checks |

## Requirements

- ROS 2 Humble and a built workspace (`colcon build --symlink-install`).
- PX4 SITL already running with the matching variant in Gazebo.
- MicroXRCE-DDS Agent already listening on UDP `8888`.
- For `detector:=true`: the `~/yolo_env` virtual environment, `ultralytics`,
  `packaging>=24.2`, and a YOLO `.pt` weights file.
- A real terminal for the safety node keyboard. If the launch is started from a
  non-interactive process, pass `keyboard:=false`.

## Quick start

From `f550_ws/`. The wrapper builds the workspace, sources ROS 2 and the install
space, activates the YOLO venv only when needed, and then runs the launch file.

```bash
# No camera: control + safety + telemetry.
scripts/run_bringup.sh --variant f550

# No camera: safety + telemetry only.
scripts/run_bringup.sh --variant f550 --no-control

# Camera variant: control + safety + telemetry + raw camera viewer.
scripts/run_bringup.sh --variant f550_detailed_mono_cam_down

# Camera variant plus YOLO annotations in the same viewer.
scripts/run_bringup.sh --variant f550_detailed_mono_cam_down \
  --detector --model "$PWD/models/best.pt"

# Autonomous mission with explicit ENU ball/drop coordinates.
scripts/run_bringup.sh --variant f550_detailed_mono_cam_down \
  --initial-mode ball_retriever \
  ball_x:=2.0 ball_y:=1.0 ball_z:=-0.5 \
  drop_x:=5.0 drop_y:=1.0 drop_z:=-0.5

# Only check the environment; do not build or launch.
scripts/run_bringup.sh --check --variant f550 --detector
```

The equivalent direct launch command, after building and sourcing manually, is:

```bash
ros2 launch f550_bringup bringup.launch.py \
  variant:=f550_detailed_mono_cam_down detector:=true \
  model_path:="$PWD/models/best.pt"
```

## Launch files

### `bringup.launch.py`

The main entry point. It declares every argument once and uses an
`OpaqueFunction` to validate the combination before creating actions. Invalid
combinations log an `ERROR:` message and shut down cleanly instead of starting
half of the stack.

The camera launch from `f550_vision` is included when `camera:=true`. The
detector launch is included with `start_camera:=false` when `detector:=true`, so
there is only one `parameter_bridge` and one viewer. The viewer subscribes to
both `/camera_down/image_raw` and `/camera_down/image_annotated`; it shows
bounding boxes whenever annotated frames are fresh and falls back to the raw
image after `1.0 s`. Therefore it does not matter whether the detector is
started before or after the camera.

### `no_camera.launch.py`

Preset that forces `camera:=false` and `detector:=false`. Useful for `f550`,
`f550_simple` and `f550_patas`. All other arguments still apply.

### `with_camera.launch.py`

Preset that forces `camera:=true` and defaults `variant` to
`f550_detailed_mono_cam_down`. YOLO remains off unless `detector:=true` is
passed. Use it with `f550_simple_mono_cam_down` or `f550_patas_mono_cam_down` by
overriding `variant`.

## Parameters

| Argument | Default | Meaning |
|---|---|---|
| `variant` | `f550` | Installed variant folder: `f550`, `f550_simple`, `f550_patas` or a `*_mono_cam_down` variant |
| `camera` | `auto` | `auto` derives camera support from `variant`; `true`/`false` override it |
| `control` | `true` | Start `offboard_node` and `ball_retriever_node` |
| `safety` | `true` | Start the arbitration node; required when `control:=true` |
| `telemetry` | `true` | Start the read-only `telemetry_monitor` |
| `initial_mode` | `offboard` | Initial arbiter mode: `offboard`, `ball_retriever`, `emergency`, `emergency_hold` |
| `keyboard` | `true` | Let the safety node read the terminal keyboard |
| `joy_topic` | `''` | Optional `sensor_msgs/msg/Joy` topic for a future RC bridge |
| `joy_deadzone` | `0.2` | Axis threshold that counts as manual joystick input |
| `ball_x`, `ball_y` | `0.0` | Ball position in Gazebo world ENU coordinates (East, North) |
| `ball_z` | `0.0` | Ball height in PX4 NED coordinates (positive down) |
| `drop_x`, `drop_y` | `0.0` | Drop-off position in Gazebo world ENU coordinates |
| `drop_z` | `0.0` | Drop-off height in PX4 NED coordinates |
| `world` | `tenis` | Gazebo world name |
| `model` | `''` | Spawned Gazebo model; empty becomes `<variant>_0` |
| `link` | `camera_link` | Link holding the downward camera |
| `sensor` | `camera` | Camera sensor name |
| `gz_image_topic` | `''` | Full Gazebo image topic; overrides `world`/`model`/`link`/`sensor` |
| `gz_info_topic` | `''` | Gazebo `camera_info` topic; empty means beside the image |
| `viewer` | `true` | Start `camera_viewer` when there is a camera |
| `show_window` | `true` | Open the OpenCV window; `false` keeps FPS logging only |
| `detector` | `false` | Start YOLO and publish annotated frames |
| `model_path` | `''` | Absolute path to YOLO weights; required when `detector:=true` |
| `conf_threshold` | `0.4` | Minimum detector confidence |
| `target_labels` | `''` | Comma-separated class names; empty keeps every class |
| `max_rate_hz` | `5.0` | Maximum detector publication rate |
| `device` | `''` | Empty is automatic; use `cpu` or `0` to force a device |
| `annotated_topic` | `/camera_down/image_annotated` | Topic carrying frames with bounding boxes |

## Control arbitration

The safety node is the only process that reads the keyboard and the only source
of `/clawdrone/control_mode`. Both control nodes subscribe to that latched topic
and publish PX4 commands only when selected. This prevents them from fighting
over `/fmu/in/offboard_control_mode`, `/fmu/in/trajectory_setpoint` and
`/fmu/in/vehicle_command`.

| State | Active publisher | PX4 action from safety |
|---|---|---|
| `offboard` | `offboard_node` | None; offboard requests OFFBOARD and arms |
| `ball_retriever` | `ball_retriever_node` | None; the mission requests OFFBOARD and arms |
| `emergency` | none | `VEHICLE_CMD_DO_SET_MODE` → POSCTL (`param2=3.0`) |
| `emergency_hold` | `offboard_node` | None; offboard publishes the captured position |

### Keys handled by the safety node

| Key | Action |
|---|---|
| `m` | Toggle `offboard` ↔ `ball_retriever`; from an emergency state, return to `offboard` |
| `e` | Emergency: silence both controllers and send POSCTL to PX4 |
| `h` | Hold: capture the latest PX4 local position and freeze there with `offboard_node` |
| Arrow keys, `w`, `s` | Manual flight steps; during a mission they force takeover to `offboard` first |
| `c` | Ask for an exact `X Y Z` target and forward it to `offboard_node` |
| `q` | Shut the launch down |

Every transition is written to the ROS log and published as text on
`/clawdrone/control_events`. The current state is latched on
`/clawdrone/control_mode`:

```bash
ros2 topic echo /clawdrone/control_mode
ros2 topic echo /clawdrone/control_events
```

### Automatic manual takeover

`/clawdrone/manual_activity` (`std_msgs/msg/Bool`) is the generic signal for
manual input. Any `true` value while in `ball_retriever` switches to `offboard`
before applying the command. The keyboard already publishes it. A future RC
bridge can publish to the same topic, or configure `joy_topic` so the safety
node listens to `sensor_msgs/msg/Joy` directly. Any axis beyond `joy_deadzone`
or any pressed button produces the same takeover.

When the mission is selected again after a takeover, it **restarts**: it first
climbs to transit altitude (`z = -5.0` NED), then flies to the ball coordinates
and begins a fresh pickup cycle. It does not resume the interrupted step.

## Topics created by the launch

| Topic | Type | Notes |
|---|---|---|
| `/clawdrone/control_mode` | `std_msgs/msg/String` | Latched active mode |
| `/clawdrone/control_events` | `std_msgs/msg/String` | Human-readable transition trail |
| `/clawdrone/manual_cmd` | `std_msgs/msg/String` | Flight tokens: `x+`, `x-`, `y+`, `y-`, `z-`, `z+`, `coord X Y Z` |
| `/clawdrone/manual_activity` | `std_msgs/msg/Bool` | Manual-input signal, including Joy bridge |
| `/clawdrone/hold_position` | `std_msgs/msg/Float32MultiArray` | Latched captured position for `emergency_hold` |
| `/emergency_override` | `std_msgs/msg/Bool` | Legacy emergency topic; `true` behaves like `e` |
| `/camera_down/image_raw` | `sensor_msgs/msg/Image` | Gazebo camera bridge |
| `/camera_down/image_annotated` | `sensor_msgs/msg/Image` | YOLO output, when `--detector` is used |

## Verification

Static checks (no simulator required):

```bash
cd f550_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to f550_bringup
source install/setup.bash
python3 -m pytest src/f550_bringup/test src/f550_control/test/test_control_mode.py -q
```

Runtime smoke test, with PX4 and the agent already running:

```bash
source install/setup.bash
ros2 launch f550_bringup no_camera.launch.py
ros2 node list
# Expect /offboard_hybrid_control, /ball_retriever_node, /safety_node and
# /telemetry_monitor. Press m, e and h and watch /clawdrone/control_events.
```

For a camera variant, use `ros2 launch f550_bringup with_camera.launch.py` and
check that `/camera_down/image_raw` exists. Add `detector:=true model_path:=/...`
to see bounding boxes in the same viewer.

## Known limitations

- `e` and `/emergency_override` change PX4 to POSCTL; they do not guarantee a
  hover without a manual RC source. Use `h` for a deterministic position hold
  based on the last local-position estimate.
- `emergency_hold` is intentionally implemented by reusing `offboard_node` as a
  temporary holder. It is temporary logic, not a dedicated hold node.
- The offboard node stays silent until safety publishes a mode. Running it
  alone without `safety_node` no longer arms the vehicle.
- Pickup and drop-off are still timed pauses without sensor confirmation.
- No balls are detected by the mission node; YOLO annotations are only shown in
  the camera viewer and are not fed back to the controller yet.

## See also

- [`f550_control` README](../f550_control/README.md) — arbitration details and parameters.
- [`f550_vision` README](../f550_vision/README.md) — camera, viewer and detector options.
- [Helper scripts README](../../scripts/README.md) — `run_bringup.sh` and `run_detector.sh`.
- [World coordinate conventions](../../../px4-f550-gz/worlds/README.md#coordinate-frames).
