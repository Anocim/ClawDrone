# f550_bringup

Parameterized ROS 2 launch files for the F550. One command selects the model
variant and starts the desired control, safety, telemetry, camera and YOLO
detector nodes.

PX4 SITL, Gazebo Sim and MicroXRCE-DDS Agent are **external** and must already
be running; see the [repository installation guide](../../../README.md#installation)
and the [terminal layout](../../../README.md#terminal-layout-and-sourcing).

## Contents

| Section | What it answers |
|---|---|
| [Quick start](#quick-start) | Which command to run for each scenario |
| [Node matrix](#node-matrix) | Which nodes appear for each variant and flag |
| [Launch files](#launch-files) | What each launch file does |
| [Parameters](#parameters) | All arguments, grouped by purpose |
| [Control arbitration](#control-arbitration) | Who publishes PX4 commands and how keys work |
| [Topics](#topics) | ROS interfaces created by the launch |
| [Verification](#verification) | Static and runtime checks |
| [Limitations](#limitations) | Known safety and mission constraints |

## Quick start

From `f550_ws/`. The wrapper builds the workspace, sources ROS 2 and
`install/setup.bash`, activates `~/yolo_env` only with `--detector`, and then
launches. A normal call always launches; `--check` is only a preflight report.

```bash
# No camera: control + safety + telemetry.
scripts/run_bringup.sh --variant f550

# No camera: safety + telemetry only.
scripts/run_bringup.sh --variant f550 --no-control

# Camera variant: raw camera viewer, YOLO off by default.
scripts/run_bringup.sh --variant f550_mono_cam_down

# Camera variant with YOLO annotations in the same viewer.
scripts/run_bringup.sh --variant f550_mono_cam_down \
  --detector --model "$PWD/models/best.pt"

# Autonomous mission: no ball coordinates, the camera finds the closest ball.
scripts/run_bringup.sh --variant f550_mono_cam_down --initial-mode ball_retriever \
  --detector --model "$PWD/models/best.pt" \
  drop_x:=5.0 drop_y:=1.0 drop_height:=1.2
```

Direct launch, after building and sourcing manually:

```bash
ros2 launch f550_bringup bringup.launch.py \
  variant:=f550_mono_cam_down detector:=true \
  model_path:="$PWD/models/best.pt"
```

## Node matrix

| Scenario | Control nodes | Safety | Telemetry | Camera bridge + viewer | YOLO |
|---|---|---|---|---|---|
| `f550`, `f550_simple`, `f550_patas` | yes | yes | yes | no | no |
| Same with `--no-control` | no | yes | yes | no | no |
| `*_mono_cam_down` | yes | yes | yes | yes | no |
| `*_mono_cam_down --detector` | yes | yes | yes | yes | yes |

Control is started as a pair: `offboard_node` and `ball_retriever_node` are
both launched, but only the node selected by safety publishes. `control:=false`
removes both. `safety:=true` is required when control is enabled.

## Launch files

| File | Role |
|---|---|
| `bringup.launch.py` | Main entry point. Validates arguments, then creates the selected actions |
| `no_camera.launch.py` | Preset that forces `camera:=false` and `detector:=false` |
| `with_camera.launch.py` | Preset that forces `camera:=true` and defaults to `f550_mono_cam_down` |

`bringup.launch.py` includes `f550_vision/camera.launch.py` once when a camera
is present. With `detector:=true` it includes `detector.launch.py` using
`start_camera:=false`, so there is only one bridge and one viewer. The viewer
subscribes to both raw and annotated topics and switches to annotated frames
while they are fresh; it falls back to raw after `1.0 s`. Launch order therefore
does not affect where the boxes are displayed.

## Parameters

All arguments can be used with any launch file. `run_bringup.sh` options such as
`--variant`, `--detector` and `--initial-mode` are shortcuts for these names.

### Node selection

| Argument | Default | Meaning |
|---|---|---|
| `variant` | `f550` | `f550`, `f550_simple`, `f550_patas` or a `*_mono_cam_down` variant |
| `camera` | `auto` | `auto` derives camera support from `variant`; `true`/`false` override it |
| `control` | `true` | Start both control nodes |
| `safety` | `true` | Start arbitration; required with `control:=true` |
| `telemetry` | `true` | Start the read-only telemetry monitor |
| `initial_mode` | `offboard` | `offboard`, `ball_retriever`, `emergency` or `emergency_hold` |
| `keyboard` | `true` | Allow the safety node to read the controlling terminal |
| `joy_topic` | `''` | Optional `sensor_msgs/msg/Joy` topic for future RC takeover |
| `joy_deadzone` | `0.2` | Axis threshold that counts as manual joystick input |

### Mission coordinates

| Argument | Default | Meaning |
|---|---|---|
| `drop_x`, `drop_y` | `0.0` | Drop-off position in Gazebo world ENU coordinates |
| `drop_height` | `1.2` | Drop-off height above the ground, m (positive up) |
| `search_height` | `1.5` | Height where the closest ball is searched, m |
| `grab_height` | `0.35` | Camera height above the ball where the descent stops, m |
| `transit_height` | `2.0` | Height used to carry the ball, m |
| `ball_diameter` | `0.066` | Real ball diameter, m (tennis 0.066, padel 0.065) |
| `max_speed` | `0.20` | Autonomous speed limit, m/s (values above 0.20 are clamped) |

### Camera and detector

| Argument | Default | Meaning |
|---|---|---|
| `world` | `tenis` | Gazebo world name |
| `model` | `''` | Spawned Gazebo model; empty becomes `<variant>_0` |
| `link` | `camera_link` | Link holding the downward camera |
| `sensor` | `camera` | Camera sensor name |
| `gz_image_topic` | `''` | Full Gazebo image topic; overrides `world`/`model`/`link`/`sensor` |
| `gz_info_topic` | `''` | Gazebo `camera_info` topic; empty means beside the image |
| `viewer` | `true` | Start `camera_viewer` when there is a camera |
| `show_window` | `true` | Open the OpenCV window; `false` keeps FPS logging only |
| `detector` | `false` | Start YOLO and publish annotated frames |
| `model_path` | `''` | Absolute path to YOLO weights; required with `detector:=true` |
| `conf_threshold` | `0.4` | Minimum detector confidence |
| `target_labels` | `''` | Comma-separated class names; empty keeps every class |
| `max_rate_hz` | `5.0` | Maximum detector publication rate |
| `device` | `''` | Empty is automatic; use `cpu` or `0` to force a device |
| `annotated_topic` | `/camera_down/image_annotated` | Topic carrying frames with bounding boxes |

## Control arbitration

Safety is the only node that reads the keyboard and the only source of
`/clawdrone/control_mode`. Both control nodes subscribe to the latched mode and
publish only when selected. They never compete for `/fmu/in/...`.

| State | Active publisher | PX4 action from safety |
|---|---|---|
| `offboard` | `offboard_node` | None; offboard requests OFFBOARD and arms |
| `ball_retriever` | `ball_retriever_node` | None; the mission requests OFFBOARD and arms |
| `emergency` | none | `VEHICLE_CMD_DO_SET_MODE` → POSCTL (`param2=3.0`) |
| `emergency_hold` | `offboard_node` | None; setpoint is the captured local position |

### Keys

ROS 2 launch does not pass the parent terminal to child processes, so the safety
node opens the controlling terminal through `/dev/tty`. The keys work with
`ros2 launch` as well as with `ros2 run`.

| Key | Action |
|---|---|
| `m` | Toggle `offboard` ↔ `ball_retriever`; from an emergency state return to `offboard` |
| `e` | Silence both controllers and send POSCTL to PX4 |
| `h` | Capture the current position and freeze there with `offboard_node` |
| Arrow keys / `w` / `s` | One 0.5 m step; during a mission they force takeover to `offboard` first |
| `c` | Prompt for an exact `X Y Z` offboard target |
| `q` | Shut the launch down |

### Manual takeover

`/clawdrone/manual_activity` is the generic manual-input signal. Any `true`
value during `ball_retriever` switches to `offboard` before the command is
applied. The keyboard already publishes it. A future RC bridge can publish to
the same topic, or `joy_topic` can be set so safety reads `sensor_msgs/msg/Joy`
directly. Any axis beyond `joy_deadzone` or any pressed button triggers takeover.

Returning to `ball_retriever` after a takeover **restarts** the mission: climb
to `search_height`, pick the closest ball seen by the camera, then begin a fresh
pickup cycle. `ball_retriever` needs the camera variant and `--detector`. It does not resume the interrupted step.

## Topics

| Topic | Type | Notes |
|---|---|---|
| `/clawdrone/control_mode` | `std_msgs/msg/String` | Latched active mode |
| `/clawdrone/control_events` | `std_msgs/msg/String` | Human-readable transition trail |
| `/clawdrone/manual_cmd` | `std_msgs/msg/String` | `x+`, `x-`, `y+`, `y-`, `z-`, `z+`, `coord X Y Z` |
| `/clawdrone/manual_activity` | `std_msgs/msg/Bool` | Manual-input signal, including Joy bridge |
| `/clawdrone/hold_position` | `std_msgs/msg/Float32MultiArray` | Latched captured position for `emergency_hold` |
| `/emergency_override` | `std_msgs/msg/Bool` | Legacy emergency topic; `true` behaves like `e` |
| `/camera_down/image_raw` | `sensor_msgs/msg/Image` | Gazebo camera bridge |
| `/camera_down/image_annotated` | `sensor_msgs/msg/Image` | YOLO output with bounding boxes |

Inspect arbitration from another sourced terminal:

```bash
ros2 topic echo /clawdrone/control_mode
ros2 topic echo /clawdrone/control_events
```

## Verification

Static checks, no simulator required:

```bash
cd f550_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to f550_bringup
source install/setup.bash
python3 -m pytest src/f550_bringup/test src/f550_control/test/test_control_mode.py -q
```

Runtime smoke test, with PX4 and the agent already running:

```bash
ros2 launch f550_bringup no_camera.launch.py
ros2 node list
```

Expect `/offboard_hybrid_control`, `/ball_retriever_node`, `/safety_node` and
`/telemetry_monitor_node`. Press `m`, `e` and `h`, then watch
`/clawdrone/control_events`.

## Limitations

- `e` and `/emergency_override` select POSCTL; they do not guarantee a hover
  without a manual RC source. Use `h` for a deterministic position hold based
  on the last local-position estimate.
- `emergency_hold` reuses `offboard_node` as a temporary holder, not a dedicated
  node.
- Control nodes stay silent until safety publishes a mode. Running one alone no
  longer arms the vehicle.
- Pickup and drop-off are timed pauses without sensor confirmation.
- YOLO annotations are shown in the camera viewer but are not fed back to the
  mission controller yet.

## See also

- [`f550_control` README](../f550_control/README.md) — node parameters and arbitration details.
- [`f550_vision` README](../f550_vision/README.md) — camera, viewer and detector options.
- [Helper scripts README](../../scripts/README.md) — `run_bringup.sh` and `run_detector.sh`.
- [World coordinate conventions](../../../px4-f550-gz/worlds/README.md#coordinate-frames).
