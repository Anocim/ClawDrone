# Installing the workspace dependencies

Dependencies come from four places. Each one has its own mechanism, so each
one is listed where its tool expects it. See the
[repository README](../README.md#manual-alternative-one-terminal-per-process)
for the complete launch example once everything is installed.

| What | Where it is declared | Installed with |
| --- | --- | --- |
| ROS packages and system libraries used by a package (`vision_msgs`, `python3-numpy`, ...) | `<exec_depend>` in each `package.xml` | `rosdep` |
| Gazebo-ROS bridge for Gazebo Harmonic | this file (OSRF repository) | `apt`, by hand |
| Python packages for YOLO (`ultralytics`, `numpy<2`, `torch`) | `requirements-vision.txt` | `scripts/setup_vision_env.sh` |
| PX4 models, airframes, meshes and worlds | `variants/`, `third_party/` and `worlds/` of **this** repository (`px4-f550-gz/`) | `px4-f550-gz/install.sh` |

## 1. Gazebo-ROS bridge (Gazebo Harmonic + ROS 2 Humble)

The stock `ros-humble-ros-gz*` packages target Gazebo Fortress. For Harmonic use
the OSRF packages; they replace `ros-humble-ros-gz-interfaces`.

```bash
sudo apt install ros-humble-ros-gzharmonic
source /opt/ros/humble/setup.bash
ldd $(ros2 pkg prefix ros_gz_bridge)/lib/ros_gz_bridge/parameter_bridge | grep -i transport
# expected: gz-transport13
```

## 2. ROS dependencies with rosdep

```bash
sudo rosdep init        # only once per machine; fails harmlessly if already done
rosdep update
cd f550_ws
rosdep install --from-paths src --ignore-src -r -y --skip-keys ros_gz_bridge
```

`--skip-keys ros_gz_bridge` is required: rosdep would otherwise install the
Fortress bridge over the Harmonic one from step 1.

## 3. Python environment for the detector

```bash
sudo apt install python3.10-venv
scripts/setup_vision_env.sh            # CPU-only PyTorch; add --cuda for NVIDIA
source ~/yolo_env/bin/activate
python3 -c "from ultralytics import YOLO; print(YOLO('$HOME/ClawDrone/f550_ws/models/best.pt').names)"
```

The script installs `packaging>=24.2` inside the venv as well. Without it,
building with the venv active fails on Ubuntu 22.04 with
`TypeError: canonicalize_version() got an unexpected keyword argument
'strip_trailing_zero'` (setuptools 78+ vs the system's packaging 21.3). Never
fix that with `sudo pip3`: keep ROS's system packages untouched.

Model weights (`*.pt`) are large and must not be committed. Put your file in
`f550_ws/models/` (the folder is versioned with a `.gitkeep`, but its contents
are ignored by its own `.gitignore`), then pass its absolute path with
`model_path:=`. See [`models/README.md`](models/README.md).

## 4. Build the workspace (environment active)

```bash
source /opt/ros/humble/setup.bash
source ~/yolo_env/bin/activate
cd f550_ws
python3 -m colcon build --symlink-install
source install/setup.bash
```

Use that same order when launching: ROS 2 first, then the venv, then the
workspace. Building without the venv gives the node a `/usr/bin/python3`
shebang, which cannot import `ultralytics`. `detector.launch.py` already forces
the active venv's interpreter at launch time.

Verify the build before launching:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon list
python3 -m pytest src/f550_bringup/test src/f550_control/test/test_control_mode.py -q
colcon test --packages-select f550_bringup f550_control f550_vision f550_monitor
colcon test-result --verbose
```

Two wrappers perform the whole setup automatically:

```bash
# Full bringup; activates the venv only with --detector:
scripts/run_bringup.sh --variant f550_mono_cam_down --detector \
  --model "$PWD/models/best.pt"

# Detector only:
scripts/run_detector.sh
```

Both source ROS 2 and the workspace, run `colcon build --symlink-install`,
repair `packaging` and detector console scripts when necessary, and then call
`ros2 launch`. Use `--check` to report problems without launching. Details are
in [`scripts/README.md`](scripts/README.md) and
[`src/f550_vision/README.md`](src/f550_vision/README.md#which-python-runs-the-detector).

## 5. PX4 side

From this repository, run the installer with the PX4 checkout as an argument.
It copies the models, airframes, bundled meshes and the `tenis` world, and
registers the make targets:

```bash
cd ClawDrone/px4-f550-gz
./install.sh --list
./install.sh --px4 ~/PX4-Autopilot
```

See [px4-f550-gz/README.md](../px4-f550-gz/README.md#installation) for all
options, the list of variants and the manual equivalent.
