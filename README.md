# ClawDrone

Simulation and control stack for a DJI F550 hexacopter: PX4 SITL + Gazebo Sim
models, plus a ROS 2 Humble workspace for control, telemetry monitoring and a
downward camera with optional YOLO bounding boxes.

This repository lives on the `Simulation_Control` branch. Tested with Ubuntu
22.04.5, ROS 2 Humble, PX4 `95ede794c0`, Gazebo Sim 8.10 (Harmonic) and
Micro-XRCE-DDS Agent `v2.4.2`.

**Read this first:** PX4 SITL, Gazebo Sim and Micro-XRCE-DDS Agent are external
processes. The ROS launcher never starts them. You need three terminals for a
normal session, and a fourth only if you run the detector separately.

## Installation

Do these steps once, in this order. Paths below assume
`~/ClawDrone/ClawDrone` and `~/PX4-Autopilot`.

### 1. ROS 2 Humble and system packages

```bash
sudo apt update
sudo apt install ros-humble-ros-gzharmonic ros-humble-vision-msgs python3.10-venv
source /opt/ros/humble/setup.bash
```

The stock `ros-humble-ros-gz*` packages target Gazebo Fortress. The Harmonic
bridge from the OSRF repository is required and replaces
`ros-humble-ros-gz-interfaces`.

### 2. Workspace dependencies

```bash
cd ~/ClawDrone/ClawDrone/f550_ws
sudo rosdep init 2>/dev/null || true       # harmless if already initialized
rosdep update
rosdep install --from-paths src --ignore-src -r -y --skip-keys ros_gz_bridge
```

`--skip-keys ros_gz_bridge` prevents rosdep from installing the Fortress
bridge over the Harmonic one.

### 3. YOLO Python environment

```bash
cd ~/ClawDrone/ClawDrone/f550_ws
scripts/setup_vision_env.sh                # CPU PyTorch; add --cuda for NVIDIA
source ~/yolo_env/bin/activate
python3 -c "from ultralytics import YOLO; print('YOLO OK')"
```

The environment is created with `--system-site-packages` so `rclpy` remains
visible. It installs `numpy<2`, `packaging>=24.2`, PyTorch and the packages in
[`requirements-vision.txt`](f550_ws/requirements-vision.txt). Model weights are
not committed: put your `best.pt` in
[`f550_ws/models/`](f550_ws/models/README.md) and pass its absolute path with
`--model` or `model_path:=`.

### 4. PX4 models, airframes, meshes and world

```bash
cd ~/ClawDrone/ClawDrone/px4-f550-gz
./install.sh --list
./install.sh --px4 ~/PX4-Autopilot --variant all
```

Use the **folder name** as `--variant`. The detailed base model is `f550`; its
camera variant is `f550_mono_cam_down` (no `detailed` in the name). Camera
variants install their base model automatically through their `requires` file.
See the [variant table](#variants) and the
[installer README](px4-f550-gz/README.md#installation).

### 5. Micro-XRCE-DDS Agent (external build)

```bash
git clone -b v2.4.2 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git ~/MicroXRCE-DDS-Agent
cd ~/MicroXRCE-DDS-Agent
sed -i 's/set(_fastdds_tag 2.12.x)/set(_fastdds_tag v2.12.2)/' CMakeLists.txt
mkdir -p build && cd build
cmake ..
make -j"$(nproc)"
sudo make install
```

The `sed` line replaces a retired Fast-DDS branch with its `v2.12.2` tag. Build
the agent once, outside this repository, and keep it running during sessions.

### 6. Build the ROS workspace

Use this order when building or launching manually: ROS 2 first, then the YOLO
venv **only if the detector is needed**, then the workspace.

```bash
source /opt/ros/humble/setup.bash
source ~/yolo_env/bin/activate              # optional; required for YOLO
cd ~/ClawDrone/ClawDrone/f550_ws
python3 -m colcon build --symlink-install
source install/setup.bash
```

`scripts/run_bringup.sh` and `scripts/run_detector.sh` perform this build and
source sequence automatically. The launcher activates the venv only with
`--detector`.

Full dependency details are in [`f550_ws/INSTALL.md`](f550_ws/INSTALL.md).

## Verify the installation

Run these checks before starting a flight session. No simulator is needed for
the first four.

```bash
# ROS workspace packages
source /opt/ros/humble/setup.bash
cd ~/ClawDrone/ClawDrone/f550_ws
source install/setup.bash
colcon list
# expect: f550_bringup, f550_control, f550_monitor, f550_vision, px4_msgs

# Pure logic tests
python3 -m pytest src/f550_bringup/test src/f550_control/test/test_control_mode.py -q
colcon test --packages-select f550_bringup f550_control f550_vision f550_monitor
colcon test-result --verbose
# expect: 0 errors, 0 failures, 1 skipped

# Installed PX4 variants and targets
cd ~/ClawDrone/ClawDrone/px4-f550-gz
./install.sh --list
# expect f550_mono_cam_down -> make px4_sitl gz_f550_mono_cam_down

# Gazebo bridge version
source /opt/ros/humble/setup.bash
ldd "$(ros2 pkg prefix ros_gz_bridge)/lib/ros_gz_bridge/parameter_bridge" | grep -i transport
# expect gz-transport13 (Gazebo Harmonic)

# Launch arguments without starting nodes
ros2 launch f550_bringup bringup.launch.py --show-args
scripts/run_bringup.sh --check --variant f550_mono_cam_down --detector
```

`--check` is only a preflight report: it never builds or launches. A normal
`scripts/run_bringup.sh ...` call always launches. Once PX4 and the agent are
running, `ros2 topic list` must contain `/fmu/in/...` and `/fmu/out/...`. With
bringup running it also contains `/clawdrone/control_mode` and
`/clawdrone/control_events`.

## Launch a session

### Terminal layout and sourcing

| Terminal | Process | Working directory | Sourcing |
|---|---|---|---|
| 1 | Micro XRCE-DDS Agent | anywhere | `source /opt/ros/humble/setup.bash` is optional but harmless |
| 2 | PX4 SITL + Gazebo Sim | `~/PX4-Autopilot` | none; PX4 starts Gazebo itself |
| 3 | ROS bringup (control, safety, telemetry, optional camera/YOLO) | `~/ClawDrone/ClawDrone/f550_ws` | the wrapper does it; manually use ROS → venv (only for YOLO) → workspace |
| 4 (optional) | Standalone detector or manual viewer | `~/ClawDrone/ClawDrone/f550_ws` | wrapper, or ROS → venv → workspace |

A normal wrapper session uses **three terminals**. Terminal 4 exists only when
you launch `run_detector.sh` or individual vision nodes by hand. Telemetry is
already included in terminal 3.

### Terminal 1 — Micro XRCE-DDS Agent

```bash
source /opt/ros/humble/setup.bash          # optional
MicroXRCEAgent udp4 -p 8888
```

Leave this running. PX4 connects automatically to UDP port `8888`.

### Terminal 2 — PX4 SITL + Gazebo Sim

```bash
cd ~/PX4-Autopilot
make px4_sitl gz_f550                      # detailed, no camera
# or:
make px4_sitl gz_f550_mono_cam_down        # detailed with downward camera
# or:
make px4_sitl gz_f550_simple
make px4_sitl gz_f550_patas
make px4_sitl gz_f550_simple_mono_cam_down
make px4_sitl gz_f550_patas_mono_cam_down
# Use the tennis world explicitly when needed:
PX4_GZ_WORLD=tenis make px4_sitl gz_f550_mono_cam_down
```

No ROS sourcing is needed here. The PX4 shell (`pxh>`) still offers
`commander arm` and `commander takeoff` for manual flying.

### Terminal 3 — ROS 2 bringup

The wrapper builds `f550_bringup` and its dependencies, sources ROS 2 and the
install space, activates `~/yolo_env` only with `--detector`, and then launches.
Run it from `f550_ws/`:

```bash
cd ~/ClawDrone/ClawDrone/f550_ws

# Detailed model, no camera: control + safety + telemetry.
scripts/run_bringup.sh --variant f550

# Safety + telemetry only.
scripts/run_bringup.sh --variant f550 --no-control

# Detailed model with downward camera: raw viewer, YOLO off.
scripts/run_bringup.sh --variant f550_mono_cam_down --no-window

# Same with YOLO bounding boxes in the viewer.
scripts/run_bringup.sh --variant f550_mono_cam_down \
  --detector --model "$PWD/models/best.pt"

# Start directly in the autonomous mission.
scripts/run_bringup.sh --variant f550_mono_cam_down --initial-mode ball_retriever \
  --detector --model "$PWD/models/best.pt" \
  drop_x:=5.0 drop_y:=1.0 drop_height:=1.2
```

The camera variant must match the PX4 target from terminal 2. Use
`--no-window` only for headless verification; omit it to open the OpenCV
preview. YOLO starts **only** with `--detector` or `detector:=true`.

If you prefer not to use the wrapper, source manually in terminal 3:

```bash
cd ~/ClawDrone/ClawDrone/f550_ws
source /opt/ros/humble/setup.bash
source ~/yolo_env/bin/activate              # only when using YOLO
source install/setup.bash
ros2 launch f550_bringup bringup.launch.py variant:=f550_mono_cam_down
```

### Terminal 4 — optional standalone detector

Use this only if you launched the camera separately and want to attach YOLO
afterwards. `scripts/run_detector.sh` handles the venv and build for you:

```bash
cd ~/ClawDrone/ClawDrone/f550_ws
scripts/run_detector.sh --model "$PWD/models/best.pt"
```

Manual equivalent, with the same sourcing order:

```bash
cd ~/ClawDrone/ClawDrone/f550_ws
source /opt/ros/humble/setup.bash
source ~/yolo_env/bin/activate
source install/setup.bash
ros2 launch f550_vision detector.launch.py \
  start_camera:=false model_path:="$PWD/models/best.pt"
```

The viewer subscribes to raw and annotated images and switches to annotated
frames as soon as they arrive, regardless of launch order.

### Wrapper options

`scripts/run_bringup.sh [options] [launch args...]`:

| Option | Default | Meaning |
|---|---|---|
| `--variant NAME` | `f550` | Installed variant folder |
| `--detector` | off | Start YOLO and publish annotated frames |
| `--model PATH` | `models/best.pt` | YOLO weights; `--model-path` is an alias |
| `--env PATH` | `~/yolo_env` | YOLO virtual environment |
| `--initial-mode NAME` | `offboard` | `offboard`, `ball_retriever`, `emergency`, `emergency_hold` |
| `--camera` / `--no-camera` | auto | Force the camera bridge on or off |
| `--no-control` | off | Do not start the two control nodes |
| `--no-safety` | off | Do not start arbitration (requires `--no-control`) |
| `--no-telemetry` | off | Do not start the telemetry monitor |
| `--no-viewer` | off | Do not start the camera viewer |
| `--no-window` | off | Keep the viewer headless; FPS logs only |
| `--no-build` | off | Reuse the existing install space |
| `--check` | off | Preflight only; never builds or launches |
| `-h`, `--help` | — | Show the script help |

Any other argument is forwarded to `ros2 launch`, for example
`drop_x:=2.0`, `conf_threshold:=0.3` or `model_path:=/abs/best.pt`. An explicit
`model_path:=...` takes precedence over `--model`.

## Manual alternative (one terminal per process)

The wrapper replaces terminals 3 and 4 above. These commands are for manual
debugging only; do not run `offboard_node`, `ball_retriever_node` and
`safety_node` separately for normal use because the control nodes stay silent
until safety publishes a mode.

**Terminal 1 — agent:**

```bash
source /opt/ros/humble/setup.bash          # optional
MicroXRCEAgent udp4 -p 8888
```

**Terminal 2 — PX4:**

```bash
cd ~/PX4-Autopilot
make px4_sitl gz_f550                      # or another target from the table
```

**Terminal 3 — full bringup:**

```bash
cd ~/ClawDrone/ClawDrone/f550_ws
source /opt/ros/humble/setup.bash
source ~/yolo_env/bin/activate              # only with YOLO
source install/setup.bash
ros2 launch f550_bringup bringup.launch.py variant:=f550
```

**Terminal 4 — detector attached to the running camera:**

```bash
cd ~/ClawDrone/ClawDrone/f550_ws
source /opt/ros/humble/setup.bash
source ~/yolo_env/bin/activate
source install/setup.bash
ros2 launch f550_vision detector.launch.py \
  start_camera:=false model_path:="$PWD/models/best.pt"
```

**Terminal 4 — telemetry only, if bringup was launched with `telemetry:=false`:**

```bash
cd ~/ClawDrone/ClawDrone/f550_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run f550_monitor telemetry_monitor
```

## Launch reference

### `f550_bringup/bringup.launch.py`

Main entry point. Accepts every argument below, including when called through
`run_bringup.sh`.

| Argument | Default | Meaning |
|---|---|---|
| `variant` | `f550` | `f550`, `f550_simple`, `f550_patas` or `*_mono_cam_down` |
| `camera` | `auto` | `auto`, `true` or `false`; `true` requires a camera variant |
| `control` | `true` | Start `offboard_node` and `ball_retriever_node` |
| `safety` | `true` | Start arbitration; required with `control:=true` |
| `telemetry` | `true` | Start the read-only telemetry monitor |
| `initial_mode` | `offboard` | `offboard`, `ball_retriever`, `emergency`, `emergency_hold` |
| `keyboard` | `true` | Allow the safety node to read `/dev/tty` |
| `joy_topic` | `''` | Optional `sensor_msgs/msg/Joy` topic for future RC input |
| `joy_deadzone` | `0.2` | Axis threshold for manual joystick activity |
| `drop_x`, `drop_y` | `0.0` | Drop-off position in Gazebo ENU |
| `drop_height` | `1.2` | Drop-off height above the ground, m (positive up) |
| `search_height` | `1.5` | Height where the closest ball is searched, m |
| `grab_height` | `0.35` | Camera height above the ball where the descent stops, m |
| `transit_height` | `2.0` | Height used to carry the ball, m |
| `ball_diameter` | `0.066` | Real ball diameter, m (tennis 0.066, padel 0.065) |
| `max_speed` | `0.20` | Autonomous speed limit, m/s (values above 0.20 are clamped) |
| `world` | `tenis` | Gazebo world name |
| `model` | `''` | Spawned Gazebo model; empty means `<variant>_0` |
| `link` | `camera_link` | Link holding the downward camera |
| `sensor` | `camera` | Camera sensor name |
| `gz_image_topic` | `''` | Full Gazebo image topic; overrides the names above |
| `gz_info_topic` | `''` | Gazebo camera info topic; empty means beside the image |
| `viewer` | `true` | Start `camera_viewer` when a camera is present |
| `show_window` | `true` | Open the OpenCV preview window |
| `detector` | `false` | Start YOLO and publish annotated frames |
| `model_path` | `''` | Absolute YOLO weights path; required with `detector:=true` |
| `conf_threshold` | `0.4` | Minimum YOLO confidence |
| `target_labels` | `''` | Comma-separated class names; empty keeps all |
| `max_rate_hz` | `5.0` | Maximum detector publication rate |
| `device` | `''` | Empty is automatic; `cpu` or `0` forces a device |
| `annotated_topic` | `/camera_down/image_annotated` | Topic with bounding boxes drawn |

Invalid combinations stop the launch with a clear error: unknown variant,
camera forced on a non-camera variant, detector without camera or weights,
unknown initial mode, or `control:=true` with `safety:=false`.

### `f550_bringup/no_camera.launch.py`

Same arguments as `bringup.launch.py`, with `camera:=false` and
`detector:=false` forced. Default variant: `f550`.

```bash
ros2 launch f550_bringup no_camera.launch.py variant:=f550_simple
```

### `f550_bringup/with_camera.launch.py`

Same arguments as `bringup.launch.py`, with `camera:=true` forced. Default
variant: `f550_mono_cam_down`. YOLO is still off unless `detector:=true` is
passed together with `model_path:=`.

```bash
ros2 launch f550_bringup with_camera.launch.py \
  detector:=true model_path:="$PWD/models/best.pt"
```

### `f550_vision/camera.launch.py`

| Argument | Default | Meaning |
|---|---|---|
| `world` | `tenis` | Gazebo world name |
| `model` | `f550_mono_cam_down_0` | Spawned model name, including the `_N` suffix |
| `link` | `camera_link` | Link holding the camera |
| `sensor` | `camera` | Camera sensor name |
| `gz_image_topic` | `''` | Full image topic; overrides the names above |
| `gz_info_topic` | `''` | Camera info topic; empty means beside the image |
| `viewer` | `true` | Start `camera_viewer` |
| `show_window` | `true` | Open the OpenCV preview window |
| `annotated_topic` | `/camera_down/image_annotated` | Detector topic with boxes |

### `f550_vision/detector.launch.py`

| Argument | Default | Meaning |
|---|---|---|
| `model_path` | required | Absolute path to the Ultralytics `.pt` file |
| `world` | `tenis` | Gazebo world name |
| `model` | `f550_mono_cam_down_0` | Spawned model name |
| `link` | `camera_link` | Link holding the camera |
| `sensor` | `camera` | Camera sensor name |
| `gz_image_topic` | `''` | Full image topic; overrides the names above |
| `gz_info_topic` | `''` | Camera info topic; empty means beside the image |
| `conf_threshold` | `0.4` | Minimum detection confidence |
| `target_labels` | `''` | Comma-separated class names; empty keeps all |
| `max_rate_hz` | `5.0` | Maximum detector publication rate |
| `device` | `''` | Empty is automatic; `cpu` or `0` forces a device |
| `start_camera` | `true` | `false` attaches to an already running camera |
| `viewer` | `true` | Show the camera; boxes appear while YOLO publishes |
| `show_window` | `true` | Open the OpenCV preview window |
| `annotated_topic` | `/camera_down/image_annotated` | Topic carrying annotated frames |

`scripts/run_detector.sh` options are documented in
[`f550_ws/scripts/README.md`](f550_ws/scripts/README.md#run_detectorsh).

## Control keys and topics

The safety node owns the keyboard, including inside `ros2 launch`, by reading
`/dev/tty` when launch gives it a pipe as stdin.

| Key | Action |
|---|---|
| `m` | Switch `offboard` ↔ `ball_retriever`; from emergency return to `offboard` |
| `e` | Silence controllers and send `VEHICLE_CMD_DO_SET_MODE` → POSCTL |
| `h` | Hold the last valid PX4 local position using `offboard_node` |
| Arrow keys, `w`, `s` | One 0.5 m step; during a mission they force takeover |
| `c` | Prompt for exact `X Y Z` coordinates for the offboard target |
| `q` | Shut the launch down |

Every transition is logged and published on `/clawdrone/control_events`; the
latched state is on `/clawdrone/control_mode`. Manual input during a mission
automatically takes control back to `offboard`. Returning to `ball_retriever`
restarts the mission by climbing to transit altitude before heading to the
ball. Full details are in the
[`f550_bringup` README](f550_ws/src/f550_bringup/README.md#control-arbitration).

## Variants

Install with the folder name, never with the airframe ID. The detailed base
model is `f550`; its camera version is `f550_mono_cam_down` — there is no
`detailed` token in any folder, launch argument or make target.

| Variant folder | Airframe ID | Make target | Requires | Description |
|---|---|---|---|---|
| `f550` | `4050_gz_f550` | `gz_f550` | — | Detailed model, 3D meshes |
| `f550_simple` | `4051_gz_f550_simple` | `gz_f550_simple` | — | Simple primitive-shape model |
| `f550_patas` | `4052_gz_f550_patas` | `gz_f550_patas` | — | Legged detailed model |
| `f550_mono_cam_down` | `4053_gz_f550_mono_cam_down` | `gz_f550_mono_cam_down` | `f550` | Detailed model with downward camera |
| `f550_simple_mono_cam_down` | `4054_gz_f550_simple_mono_cam_down` | `gz_f550_simple_mono_cam_down` | `f550_simple` | Simple model with downward camera |
| `f550_patas_mono_cam_down` | `4055_gz_f550_patas_mono_cam_down` | `gz_f550_patas_mono_cam_down` | `f550_patas` | Legged model with downward camera |

Run `./install.sh --list` from `px4-f550-gz/` to confirm the installed names.

## Repository map

| Path | What it contains | Details |
|---|---|---|
| `px4-f550-gz/` | Gazebo models, PX4 airframes, installer, worlds and bundled meshes | [README](px4-f550-gz/README.md) |
| `px4-f550-gz/variants/` | Six installable F550 variants plus the template | [README](px4-f550-gz/variants/README.md) |
| `px4-f550-gz/worlds/` | `tenis` world for ball-retrieval experiments | [README](px4-f550-gz/worlds/README.md) |
| `f550_ws/` | ROS 2 workspace: bringup, control, monitor, vision and vendored `px4_msgs` | [README](f550_ws/README.md) |
| `f550_ws/INSTALL.md` | Dependency installation | [INSTALL](f550_ws/INSTALL.md) |
| `f550_ws/scripts/` | One-command launchers and YOLO environment setup | [README](f550_ws/scripts/README.md) |
| `f550_ws/src/f550_bringup/` | Parameterized multi-node launch files | [README](f550_ws/src/f550_bringup/README.md) |

```text
ClawDrone/
|-- README.md                    # this file: install, verify and launch
|-- px4-f550-gz/                 # simulation side (installed into PX4)
|   |-- install.sh
|   |-- tools/                   # control-allocation parameter generator
|   |-- variants/                # one folder per F550 variant
|   |-- worlds/                  # tennis world
|   `-- third_party/             # bundled MRS meshes and licenses
`-- f550_ws/                     # ROS 2 side
    |-- INSTALL.md
    |-- requirements-vision.txt
    |-- scripts/                 # run_bringup.sh, run_detector.sh, env setup
    `-- src/                     # f550_bringup, f550_control, f550_monitor,
                                 # f550_vision, px4_msgs
```

`build/`, `install/` and `log/` are local `colcon` products and are not
versioned. `px4_msgs` is vendored source, not a submodule.

## Compatibility notes

- The local PX4 checkout is `95ede794c0`. The vendored `px4_msgs` snapshot was
  imported from upstream commit `2e892300d8c20d3c29e198e324a10854b40ab8d3`,
  for which upstream indicates PX4 `d354c4e504d9f22096dd6e0172aab0b7a6b44beb`.
  No published synchronization commit exists for the exact local PX4 hash:
  check message compatibility before updating either side, or use PX4's
  translation node if the versions differ.
- The `f550_patas` variant was statically reviewed against PX4
  `v1.18.0-beta1-1230-g989a01382b`; that is not a runtime guarantee. Its README
  records the checks still pending.
- The DDS agent references a retired Fast-DDS branch; the `2.12.x` → `v2.12.2`
  workaround above is required for `v2.4.2`.

## References

- [PX4-Autopilot](https://github.com/PX4/PX4-Autopilot)
- [PX4 Gazebo Simulation](https://docs.px4.io/main/en/sim_gazebo_gz/)
- [Gazebo Sim](https://gazebosim.org/docs)
- [ROS 2 Humble](https://docs.ros.org/en/humble/)
- [Micro XRCE-DDS Agent](https://github.com/eProsima/Micro-XRCE-DDS-Agent)

## License and credits

Bundled MRS mesh resources are distributed under their BSD-3-Clause license in
`px4-f550-gz/third_party/mrs_robots_description/`. They are based on the DJI
F550 description from the MRS group (CTU in Prague). Refer to the license files
before redistributing third-party resources. The vendored `px4_msgs` tree keeps
its own upstream license and documentation.
