# ClawDrone

Simulation and control stack for a DJI F550 hexacopter: PX4 SITL + Gazebo Sim
models, and a ROS 2 Humble workspace for control, telemetry monitoring and
downward-camera perception with YOLO.

This repository lives on the `Simulation_Control` branch.

## Contents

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
|-- README.md                    # this file: overview, quick start and map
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
versioned. `px4_msgs` is vendored source in this repository, not a submodule.

## Tested versions

- Ubuntu 22.04.5 LTS
- PX4-Autopilot `95ede794c0` (`v1.18.0-beta1-1084-g95ede794c0`)
- Gazebo Sim 8.10.0 (Harmonic)
- ROS 2 Humble
- Micro-XRCE-DDS Agent `v2.4.2`
- Vendored `px4_msgs` commit `2e892300d8c20d3c29e198e324a10854b40ab8d3`

## Quick start

1. Install ROS 2, the Gazebo bridge and Python dependencies:
   [f550_ws/INSTALL.md](f550_ws/INSTALL.md).
2. Set up PX4-Autopilot and install the models, airframes, meshes and worlds:
   [px4-f550-gz/README.md](px4-f550-gz/README.md#installation).
3. Start MicroXRCE-DDS Agent in its own terminal:
   [agent instructions](f550_ws/README.md#micro-xrce-dds-agent-external-dependency).
4. Start PX4 SITL with the selected variant in its own terminal:
   [variant table](#variants).
5. Start the ROS 2 nodes with `scripts/run_bringup.sh` below.

PX4 and MicroXRCE-DDS Agent are deliberately external. The ROS launcher never
starts them.

### One-command ROS 2 bringup

From `f550_ws/`, after terminals 2 and 3 are running:

```sh
# No camera: control + safety + telemetry.
scripts/run_bringup.sh --variant f550

# No camera: only safety and telemetry.
scripts/run_bringup.sh --variant f550 --no-control

# Camera variant: raw camera viewer; YOLO is off by default.
scripts/run_bringup.sh --variant f550_detailed_mono_cam_down

# Camera variant with YOLO annotations in the same viewer.
scripts/run_bringup.sh --variant f550_detailed_mono_cam_down \
  --detector --model "$PWD/models/best.pt"

# Start directly in the autonomous mission.
scripts/run_bringup.sh --variant f550 --initial-mode ball_retriever \
  ball_x:=2.0 ball_y:=1.0 ball_z:=-0.5 \
  drop_x:=5.0 drop_y:=1.0 drop_z:=-0.5
```

The wrapper builds `f550_bringup` and its dependencies with
`colcon --symlink-install`, sources ROS 2 and the install space, activates
`~/yolo_env` only when `--detector` is used, and then runs the launch file.

Use `scripts/run_bringup.sh --check` only for a preflight report; a normal call
always launches. See the [script reference](f550_ws/scripts/README.md#run_bringupsh)
for all options.

### Control keys

The safety node owns the terminal keyboard, including when it runs inside
`ros2 launch`:

| Key | Action |
|---|---|
| `m` | Switch `offboard` ↔ `ball_retriever` |
| `e` | Emergency: silence controllers and send POSCTL to PX4 |
| `h` | Hold the last known position using `offboard_node` |
| Arrow keys, `w`, `s`, `c` | Manual flight; force takeover during a mission |
| `q` | Quit the launch |

The current state is latched on `/clawdrone/control_mode` and every transition
is published on `/clawdrone/control_events`. Full details:
[f550_bringup control arbitration](f550_ws/src/f550_bringup/README.md#control-arbitration).

### Quick checks

```sh
ros2 topic list        # /fmu/in/... and /fmu/out/... while PX4 runs
colcon list            # f550_bringup, f550_control, f550_monitor, f550_vision, px4_msgs
```

## Variants

Install with the **folder name**, not with the airframe ID. Camera variants
install their base model automatically through their `requires` file.

| Variant folder | Airframe ID | Make target | Requires | Description |
|---|---|---|---|---|
| `f550` | `4050_gz_f550` | `gz_f550` | — | Detailed model, 3D meshes |
| `f550_simple` | `4051_gz_f550_simple` | `gz_f550_simple` | — | Simple primitive-shape model |
| `f550_patas` | `4052_gz_f550_patas` | `gz_f550_patas` | — | Legged detailed model |
| `f550_detailed_mono_cam_down` | `4053_gz_f550_detailed_mono_cam_down` | `gz_f550_detailed_mono_cam_down` | `f550` | Detailed model with downward camera |
| `f550_simple_mono_cam_down` | `4054_gz_f550_simple_mono_cam_down` | `gz_f550_simple_mono_cam_down` | `f550_simple` | Simple model with downward camera |
| `f550_patas_mono_cam_down` | `4055_gz_f550_patas_mono_cam_down` | `gz_f550_patas_mono_cam_down` | `f550_patas` | Legged model with downward camera |

Run `./install.sh --list` from `px4-f550-gz/` to see the same information.

## Manual alternative (one terminal per process)

The bringup script replaces terminals 3-5. Use these commands only for manual
debugging or when launching individual packages.

**Terminal 1 — Micro XRCE-DDS Agent:**

```sh
source /opt/ros/humble/setup.bash
MicroXRCEAgent udp4 -p 8888
```

**Terminal 2 — PX4 SITL + Gazebo Sim:**

```sh
cd ~/PX4-Autopilot
make px4_sitl gz_f550                # or another target from the table above
# PX4_GZ_WORLD=tenis make px4_sitl gz_f550
```

**Terminal 3 — ROS 2 nodes:**

```sh
cd ~/ClawDrone/f550_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch f550_bringup bringup.launch.py variant:=f550
```

Do not run `offboard_node`, `ball_retriever_node` and `safety_node` separately
for normal use: the two control nodes stay silent until safety publishes a mode.

**Terminal 4 — detector only, with an existing camera launch:**

```sh
cd ~/ClawDrone/f550_ws
scripts/run_detector.sh
```

**Terminal 5 — telemetry only:**

```sh
cd ~/ClawDrone/f550_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run f550_monitor telemetry_monitor
```

PX4 starts its uXRCE-DDS client automatically and connects to UDP port `8888`.
In the PX4 shell (`pxh>`), `commander arm` and `commander takeoff` remain
available for manual flying.

## Compatibility notes

- The local PX4 checkout is `95ede794c0`. The vendored `px4_msgs` snapshot was
  imported from upstream commit `2e892300d8c20d3c29e198e324a10854b40ab8d3`,
  for which upstream indicates PX4 `d354c4e504d9f22096dd6e0172aab0b7a6b44beb`.
  No published synchronization commit exists for the exact local PX4 hash:
  check message compatibility before updating either side, or use PX4's
  translation node if versions differ.
- The `f550_patas` variant was statically reviewed against PX4
  `v1.18.0-beta1-1230-g989a01382b`; that is not a runtime guarantee. Its README
  records the checks still pending.
- The DDS agent references a retired Fast-DDS branch; the installation pages
  document the `2.12.x` → `v2.12.2` workaround needed for `v2.4.2`.

## Development status

The environment supports PX4 SITL, Gazebo Sim 8, the detailed, simple and legged
F550 models, their downward-camera variants, the tennis world, and a ROS 2
Humble workspace with control, monitoring, vision and parameterized bringup.
Further work focuses on flight testing and feeding YOLO detections back into
the controller.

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
