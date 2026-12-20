# F550 ROS 2 workspace

This workspace contains the project's ROS 2 packages and the PX4 interfaces
required to build them. The Gazebo/PX4 side lives in
[`px4-f550-gz/`](../px4-f550-gz/README.md); the complete launch example is in
the [repository README](../README.md#manual-alternative-one-terminal-per-process).

## Packages

| Package | Purpose | Documentation |
|---|---|---|
| `f550_bringup` | Parameterized multi-node launch files and node selection | [src/f550_bringup/README.md](src/f550_bringup/README.md) |
| `f550_control` | Arbitration, offboard control, ball-retrieval mission and emergency handling | [src/f550_control/README.md](src/f550_control/README.md) |
| `f550_monitor` | Read-only telemetry monitoring and diagnostics | [src/f550_monitor/README.md](src/f550_monitor/README.md) |
| `f550_vision` | Downward camera bridge, viewer and YOLO ball detector | [src/f550_vision/README.md](src/f550_vision/README.md) |
| `px4_msgs` | PX4 ROS 2 interfaces, vendored in this repository | [src/px4_msgs/README.md](src/px4_msgs/README.md) (upstream) |

`px4_msgs` is deliberately included as vendored source at a pinned upstream
commit, not as a Git submodule. A normal clone therefore contains the message
definitions needed by the project without initializing another repository. Its
provenance and update procedure are described below. Its own README is the
upstream PX4 documentation: the `git clone`/apt installation steps there do
**not** apply to this vendored copy.

## Layout

```text
f550_ws/
├── INSTALL.md               # dependency installation (ROS, Gazebo bridge, YOLO)
├── README.md                # this file
├── requirements-vision.txt  # pip requirements for the detector
├── models/                  # user-supplied .pt weights (git-ignored, see models/README.md)
├── scripts/
│   ├── common.sh            # shared source/build/environment helpers
│   ├── run_bringup.sh       # one-command multi-node launch
│   ├── run_detector.sh      # one-command detector launch
│   └── setup_vision_env.sh  # creates ~/yolo_env (see scripts/README.md)
└── src/
    ├── f550_bringup/
    ├── f550_control/
    ├── f550_monitor/
    ├── f550_vision/
    └── px4_msgs/
```

`build/`, `install/` and `log/` are local `colcon` products. They are ignored
by Git and can be regenerated on any machine. In this checkout they were also
generated under `src/`; those paths are ignored as well.

## Dependencies

Install the system and Python dependencies first:
[`INSTALL.md`](INSTALL.md). It covers the Gazebo-Harmonic ROS bridge,
`rosdep` packages and the YOLO virtual environment. The Micro XRCE-DDS Agent
is an external runtime dependency and is built outside this repository.

## Build the workspace

```bash
cd f550_ws
source /opt/ros/humble/setup.bash
# If you use f550_vision, activate ~/yolo_env before building (see INSTALL.md)
colcon build --symlink-install
source install/setup.bash
```

The workspace must contain the project source and the vendored `px4_msgs`
directory. No additional clone of `px4_msgs` is required. To build only the
bringup stack and its dependencies, use:

```bash
colcon build --symlink-install --packages-up-to f550_bringup
```

[`scripts/run_bringup.sh`](scripts/README.md#run_bringupsh) performs this build
and the sourcing automatically. It activates `~/yolo_env` only when
`--detector` is requested.

## Micro XRCE-DDS Agent (external dependency)

The DDS agent is not part of this repository and must be cloned in a
directory of your choice outside the project. From that external directory:

```bash
git clone -b v2.4.2 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cd Micro-XRCE-DDS-Agent
# v2.4.2 references the retired Fast-DDS branch "2.12.x".
sed -i 's/set(_fastdds_tag 2.12.x)/set(_fastdds_tag v2.12.2)/' CMakeLists.txt
mkdir build
cd build
cmake ..
make -j$(nproc)
sudo make install
```

If `make` was already run before applying this workaround, remove only the
failed generated build directory (`rm -rf build`) and repeat the `mkdir`,
`cmake`, `make` and install commands. The required agent remains `v2.4.2`;
the change only replaces a deleted upstream branch with its `v2.12.2` release
tag.

Build the agent once. Keep its source and build directories outside the
ClawDrone checkout. For each simulation session, source the ROS 2 environment
and run:

```bash
source /opt/ros/humble/setup.bash
MicroXRCEAgent udp4 -p 8888
```

Leave the agent running while PX4 and the ROS 2 nodes are used. PX4 SITL
starts its `uxrce_dds_client` automatically and connects to UDP port `8888`.

## `px4_msgs`

`src/px4_msgs` is included as vendored source, not as a submodule. A normal
`git clone` therefore obtains the interfaces used by this project without a
second repository or a `git submodule update` step.

The origin is fixed to:

| Area | Value |
| --- | --- |
| Upstream Repo | `https://github.com/PX4/px4_msgs.git` |
| Imported commit | `2e892300d8c20d3c29e198e324a10854b40ab8d3` |
| Indicated PX4 commit by upstream | `d354c4e504d9f22096dd6e0172aab0b7a6b44beb` |

Do not edit `src/px4_msgs` by hand. When updating PX4, update these interfaces
in a separate project commit: select the compatible upstream commit, replace
the vendored tree, update this table and validate with `colcon build`. The
project history then records which PX4 interface change was adopted, and every
clone remains reproducible.

> The local PX4 checkout is `95ede794c0`; there is no `px4_msgs` synchronization
> commit published for that exact hash. Check message compatibility before
> updating the interface, or use PX4's translation node if message versions
> differ.

## Terminal layout and sourcing

A normal session uses three terminals. A fourth is needed only for a standalone
detector or individual vision nodes.

| Terminal | Process | Working directory | Sourcing |
|---|---|---|---|
| 1 | Micro XRCE-DDS Agent | anywhere | `source /opt/ros/humble/setup.bash` is optional |
| 2 | PX4 SITL + Gazebo Sim | `~/PX4-Autopilot` | none; PX4 starts Gazebo |
| 3 | ROS bringup | `~/ClawDrone/ClawDrone/f550_ws` | wrapper handles it; manually ROS → venv (YOLO only) → workspace |
| 4 (optional) | Standalone detector or viewer | same as terminal 3 | wrapper, or ROS → venv → workspace |

Manual sourcing order in terminal 3 or 4:

```bash
source /opt/ros/humble/setup.bash
source ~/yolo_env/bin/activate     # only when using YOLO
source install/setup.bash
```

The complete step-by-step session is in the
[repository README](../README.md#terminal-layout-and-sourcing).

## Running the ROS 2 nodes

The recommended path is a single launch that builds, sources and starts the
selected nodes:

```bash
# From f550_ws/, with PX4/Gazebo and MicroXRCEAgent already running.

# No camera: control + safety + telemetry.
scripts/run_bringup.sh --variant f550

# Only safety and telemetry.
scripts/run_bringup.sh --variant f550 --no-control

# Camera variant: raw camera viewer, no YOLO by default.
scripts/run_bringup.sh --variant f550_mono_cam_down

# Camera with YOLO annotations in the same viewer.
scripts/run_bringup.sh --variant f550_mono_cam_down \
  --detector --model "$PWD/models/best.pt"

# Start the autonomous mission directly.
scripts/run_bringup.sh --variant f550_mono_cam_down --initial-mode ball_retriever \
  --detector --model "$PWD/models/best.pt" \
  drop_x:=5.0 drop_y:=1.0 drop_height:=1.2
```

The safety node owns the keyboard. Press `m` to switch between `offboard` and
`ball_retriever`, `e` for POSCTL emergency, `h` to hold the current position and
`q` to quit. Flight keys during a mission force manual takeover. See the
[`f550_bringup` README](src/f550_bringup/README.md#control-arbitration) for the
full state table and topics.

After sourcing the workspace manually, the same launch can be started directly:

```bash
ros2 launch f550_bringup bringup.launch.py variant:=f550
ros2 launch f550_bringup no_camera.launch.py
ros2 launch f550_bringup with_camera.launch.py
```

Individual packages can still be launched for debugging:

```bash
ros2 run f550_monitor telemetry_monitor

# With a *_mono_cam_down variant running in PX4/Gazebo and ~/yolo_env active:
ros2 launch f550_vision camera.launch.py
ros2 launch f550_vision detector.launch.py model_path:=$PWD/models/best.pt
```

Do not start `offboard_node`, `ball_retriever_node` and `safety_node` separately
for normal use: the control nodes now stay silent until safety publishes a mode.
[`scripts/run_detector.sh`](scripts/README.md#run_detectorsh) performs the
environment setup for a standalone detector in one step. The interpreter used by
the detector and the `packaging` fix are documented in
[`src/f550_vision/README.md`](src/f550_vision/README.md#which-python-runs-the-detector).

Run the launch in a separate terminal from the DDS agent and PX4 SITL; see the
[complete launch example](../README.md#manual-alternative-one-terminal-per-process).
The control nodes publish to `/fmu/in/...`; the mission and monitor nodes read
PX4 state from `/fmu/out/...`. Parameters, topics and tests are documented in
each package README linked above.

## Verification

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon list
ros2 interface show px4_msgs/msg/VehicleCommand
ros2 topic list
```

The package list must contain `f550_bringup`, `f550_control`, `f550_monitor`,
`f550_vision` and `px4_msgs`. Once PX4 and the agent are running, the topic list
should contain `/fmu/in/...` and `/fmu/out/...`. With the bringup running it
should also contain `/clawdrone/control_mode` and `/clawdrone/control_events`.

Pure logic tests can run without a simulator:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 -m pytest src/f550_bringup/test src/f550_control/test/test_control_mode.py -q
```
