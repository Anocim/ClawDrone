# Helper scripts

| Script | Purpose |
|---|---|
| [`run_bringup.sh`](run_bringup.sh) | Build, source and launch the parameterized F550 bringup stack |
| [`run_detector.sh`](run_detector.sh) | Build, source and launch the YOLO detector in the correct venv |
| [`setup_vision_env.sh`](setup_vision_env.sh) | Create or repair the YOLO Python virtual environment |
| [`common.sh`](common.sh) | Shared environment helpers sourced by the two launchers |

PX4 SITL, Gazebo and MicroXRCE-DDS Agent are external to these scripts and must
already be running. See the
[repository README](../../README.md#manual-alternative-one-terminal-per-process).

## `run_bringup.sh`

Builds `f550_bringup` and its dependencies with `colcon --symlink-install`,
sources ROS 2 and `install/setup.bash`, activates the YOLO venv only when the
detector is requested, and finally runs `bringup.launch.py`. It also checks the
venv packages and repairs detector console scripts when needed.

```bash
# From f550_ws/, with PX4/Gazebo already running:
scripts/run_bringup.sh --variant f550
scripts/run_bringup.sh --variant f550_mono_cam_down
scripts/run_bringup.sh --variant f550_mono_cam_down \
  --detector --model "$PWD/models/best.pt"
scripts/run_bringup.sh --variant f550_mono_cam_down --initial-mode ball_retriever \
  --detector --model "$PWD/models/best.pt" \
  drop_x:=5.0 drop_y:=1.0 drop_height:=1.2

scripts/run_bringup.sh --check    # report environment problems, no build/launch
scripts/run_bringup.sh --no-build # use the existing install space
scripts/run_bringup.sh --help
```

Useful options: `--no-control`, `--no-safety`, `--no-telemetry`, `--no-viewer`,
`--no-window`, `--camera`, `--no-camera`, `--env PATH`, `--model PATH`,
`--variant NAME` and `--initial-mode NAME`. Any other argument is forwarded to
`ros2 launch`, for example `conf_threshold:=0.3`. The canonical camera variant
is `f550_mono_cam_down`; there is no `detailed` token in variant names. A
normal call always launches; `--check` is only a preflight report.

`--detector` (or `detector:=true`) is the only way to start YOLO. Camera
variants show the raw camera by default; the same viewer automatically shows
bounding boxes when the detector is present. Full parameter documentation is in
[`f550_bringup/README.md`](../src/f550_bringup/README.md).

## `run_detector.sh`

Launches only the YOLO detector with the correct Python environment in one
command. It uses the same shared helpers as `run_bringup.sh`, so the ROS/venv
source order, the `packaging>=24.2` repair and the console-script check stay
identical in both launchers.

```bash
# From f550_ws/, with PX4/Gazebo already running:
scripts/run_detector.sh
scripts/run_detector.sh --model /abs/path/best.pt conf_threshold:=0.3

scripts/run_detector.sh --check    # only report environment problems, no launch
scripts/run_detector.sh --no-build # skip the automatic rebuild
scripts/run_detector.sh --attach   # reuse an already running camera bridge/viewer
scripts/run_detector.sh --with-camera # always start a new bridge and viewer
scripts/run_detector.sh --help
```

By default it checks the ROS graph: if `camera_viewer_node` or
`camera_down_bridge` is already running it adds `start_camera:=false`, so the
existing viewer starts showing the bounding boxes instead of opening a second
bridge/window. The viewer switches topics by itself when the detector starts.

Defaults: venv `$YOLO_ENV` or `~/yolo_env`, weights
`$MODEL_PATH` or `f550_ws/models/best.pt`. A `model_path:=...` argument takes
precedence over `--model`. The venv must already exist; create it with
`setup_vision_env.sh` below.

## `setup_vision_env.sh`

Creates the Python virtual environment used by the YOLO detector in
[`f550_vision`](../src/f550_vision/README.md).

```bash
# From f550_ws/
scripts/setup_vision_env.sh                 # creates ~/yolo_env, CPU-only PyTorch
scripts/setup_vision_env.sh --cuda          # NVIDIA GPU build
scripts/setup_vision_env.sh --env /path/to/env
scripts/setup_vision_env.sh --help
```

The environment is created with `--system-site-packages` so that `rclpy` stays
visible. The script installs `numpy<2`, PyTorch (from the CPU index unless
`--cuda` is given) and the packages listed in
[`../requirements-vision.txt`](../requirements-vision.txt). It is safe to run
again.

Activate the environment **before building and running** the workspace so the
`f550_vision` executables use that Python:

```bash
source ~/yolo_env/bin/activate
cd f550_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

For manual builds, [`run_bringup.sh`](run_bringup.sh) and
[`run_detector.sh`](run_detector.sh) do all of the above automatically.

See [`INSTALL.md`](../INSTALL.md) for the full dependency installation and
[`README.md`](../README.md) for the complete launch example.
