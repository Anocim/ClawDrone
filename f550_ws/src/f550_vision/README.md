# f550_vision

Downward camera support for ClawDrone's F550 simulation (ROS 2 Humble,
`ament_python`): a Gazebo-to-ROS 2 camera bridge, a small viewer and a YOLO
(Ultralytics) detector. It never publishes PX4 commands; control and monitoring
are handled by `f550_control` and `f550_monitor`, combined by `f550_bringup`.

Pure logic lives apart from ROS so it can be tested without a simulator:
`frame_stats.py`, `image_utils.py` and `detections.py`. The nodes only adapt
them to ROS. Images are converted with NumPy instead of `cv_bridge`, because
`cv_bridge` on Humble breaks when pip installs NumPy 2.

See the [complete launch example](../../../README.md#complete-launch-example-one-terminal-per-process)
for where this package fits in a full session. For a combined session, use
[`f550_bringup`](../f550_bringup/README.md): it includes these camera launch
files once and enables YOLO only with `detector:=true` / `--detector`.

## Requirements

* The Gazebo-ROS bridge must match PX4's Gazebo (`gz sim --versions`). With
  Gazebo Harmonic on Humble install `ros-humble-ros-gzharmonic` (OSRF repo);
  it conflicts with the stock `ros-humble-ros-gz*` (Fortress) packages.
* `ros-humble-vision-msgs`.
* For the detector: `ultralytics` (pip), see below.

## Python environment for YOLO

Create the environment with the workspace helper script (it is the single
source of truth for the pip setup; see
[`scripts/README.md`](../../scripts/README.md) and
[`INSTALL.md`](../../INSTALL.md)):

```bash
cd f550_ws
scripts/setup_vision_env.sh            # CPU-only PyTorch; add --cuda for NVIDIA
source ~/yolo_env/bin/activate
```

The script creates `~/yolo_env` with `--system-site-packages` so `rclpy` stays
visible, installs `numpy<2`, PyTorch (from the CPU index unless `--cuda` is
given) and the packages in `requirements-vision.txt`. **Build the workspace
with the environment active** so the node executables use this Python. NumPy
is kept below 2 because Humble's compiled packages are built against NumPy 1
and `cv_bridge` breaks otherwise; this package converts images with NumPy
instead of `cv_bridge`.

### Which Python runs the detector

`ros2 launch` itself always runs with the system `/usr/bin/python3`; that is
normal. The detector process must use the **YOLO venv**, where Ultralytics and
PyTorch live. `detector.launch.py` checks `VIRTUAL_ENV` at startup: when a venv
is active it runs `python3 -m f550_vision.ball_detector_node` with that venv's
interpreter, instead of relying on the console script's build-time shebang.
The startup log prints the interpreter being used.

Without an active venv, the installed console script is used and its shebang
is whatever Python built the workspace:

```bash
head -n 1 install/f550_vision/lib/f550_vision/ball_detector
# expected: #!/home/<user>/yolo_env/bin/python3
```

If it points to `/usr/bin/python3`, rebuild with the venv active (see
[Build](#build)) or let [`scripts/run_detector.sh`](../../scripts/README.md)
detect and repair it. The correct sourcing order for manual sessions is:

```bash
source /opt/ros/humble/setup.bash
source ~/yolo_env/bin/activate
source install/setup.bash     # from f550_ws/
```

### Troubleshooting: `canonicalize_version()`

Building with the venv active on Ubuntu 22.04 can fail with:

```text
TypeError: canonicalize_version() got an unexpected keyword argument 'strip_trailing_zero'
```

The cause is a recent setuptools combined with the system `packaging` 21.3.
Install a recent `packaging` **inside the venv** and rebuild:

```bash
source ~/yolo_env/bin/activate
python3 -m pip install --upgrade 'packaging>=24.2'
source /opt/ros/humble/setup.bash
cd f550_ws
python3 -m colcon build --symlink-install --packages-select f550_vision
source install/setup.bash
```

`packaging>=24.2` is already in `requirements-vision.txt`, so a fresh
`setup_vision_env.sh` installs it. Do not use `sudo pip3` here: ROS and the
rest of the system must keep their own packaged version.

## Model weights

Weights are not committed. Place the Ultralytics `.pt` file in
[`f550_ws/models/`](../../models/README.md): the folder is kept in Git with a
`.gitkeep`, while a local `.gitignore` keeps every supplied weight file out of
version control. Each checkout supplies its own file. Pass its absolute path
with `model_path:=` (the example assumes `best.pt` in that folder and is run
from `f550_ws/`):

```bash
ros2 launch f550_vision detector.launch.py model_path:=$PWD/models/best.pt
```

## Build

```bash
source /opt/ros/humble/setup.bash
source ~/yolo_env/bin/activate
cd f550_ws
colcon build --symlink-install --packages-select f550_vision
source install/setup.bash
```

## Run

```bash
# Camera only (bridge + viewer)
ros2 launch f550_vision camera.launch.py

# Camera + YOLO, with boxes in the viewer (requires your weights, see above)
ros2 launch f550_vision detector.launch.py model_path:=$PWD/models/best.pt

# If a camera launch is already running, attach the detector to it:
ros2 launch f550_vision detector.launch.py start_camera:=false \
  model_path:=$PWD/models/best.pt

# or: all of the environment setup plus the launch above, in one command.
# It detects an already running camera and attaches automatically.
# (activate ~/yolo_env first; see scripts/README.md)
scripts/run_detector.sh
```

## Bounding boxes in the camera view

`camera_viewer` subscribes to `/camera_down/image_raw` **and**
`/camera_down/image_annotated`. It shows the annotated image (with the boxes
already drawn by the detector) whenever annotated frames are arriving, and
falls back to the raw image 1 second after they stop. The switch is based on
frame arrival, not on launch order, so both workflows work:

1. Detector started first, camera started later: the viewer sees annotated
   frames from the beginning.
2. Camera viewer already running, detector started later: the same window
   switches to the annotated frames as soon as the detector publishes them.

The viewer logs `Viewing annotated camera frames` / `Viewing raw camera frames`
when it changes source. Use `prefer_annotated:=false` when starting
`camera_viewer` directly if you want to force the raw image, or
`viewer:=false` in either launch file to run without a window.

Launch arguments: `world` (`tenis`), `model` (`f550_detailed_mono_cam_down_0`,
including the `_N` suffix), `link` (`camera_link`) and `sensor` (`camera`).
The bridged Gazebo topic is `/world/<world>/model/<model>/link/<link>/sensor/<sensor>/image`.
If your camera model names things differently, or the sensor sets its own
`<topic>`, pass the full topic with `gz_image_topic` (and `gz_info_topic` if
`camera_info` is not next to the image); find it with `gz topic -l | grep image`.
`camera.launch.py` also has `viewer`, `show_window` and `annotated_topic`.
`detector.launch.py` also has `start_camera` (true; set false to attach to an
already running camera), `viewer` (true, shows the boxes), `show_window`,
`annotated_topic`, `conf_threshold` (0.4), `target_labels` (comma separated,
empty keeps all classes), `max_rate_hz` (5.0) and `device` (empty = automatic).

## Topics

| Direction | Topic | Type |
| --- | --- | --- |
| Publish (bridge) | `/camera_down/image_raw` | `sensor_msgs/msg/Image` |
| Publish (bridge) | `/camera_down/camera_info` | `sensor_msgs/msg/CameraInfo` |
| Publish (detector) | `/camera_down/detections` | `vision_msgs/msg/Detection2DArray` |
| Publish (detector) | `/camera_down/image_annotated` | `sensor_msgs/msg/Image` (bgr8) |

Detections are in pixels of the processed image (box center and size). The
detector only produces the annotated image while someone subscribes to it;
`camera_viewer` is always subscribed, so its window shows the boxes whenever
the detector runs. It can also be viewed with
`ros2 run rqt_image_view rqt_image_view /camera_down/image_annotated` or an
Image display in RViz. Camera topics use sensor QoS (best effort).

## Parameters (camera_viewer_node, startup only)

| Parameter | Default | Meaning |
| --- | --- | --- |
| `topic` | `/camera_down/image_raw` | Raw image topic |
| `annotated_topic` | `/camera_down/image_annotated` | Annotated image with boxes |
| `prefer_annotated` | `true` | Show annotated frames while they arrive |
| `annotated_timeout_sec` | `1.0` | Fall back to raw after this many seconds without annotated frames |
| `show_window` | `false` | Open the OpenCV preview window (`camera.launch.py` sets it to true) |

## Parameters (ball_detector_node, startup only)

| Parameter | Default | Meaning |
| --- | --- | --- |
| `model_path` | (required) | Absolute path to the Ultralytics `.pt` file (see [Model weights](#model-weights)) |
| `conf_threshold` | 0.4 | Minimum score, in (0, 1] |
| `imgsz` | 640 | Inference size |
| `device` | `''` | `''` automatic, `cpu`, or a CUDA index such as `0` |
| `max_rate_hz` | 5.0 | Frames above this rate are skipped |
| `target_labels` | `''` | Comma-separated class names to keep |
| `annotated_topic` | `/camera_down/image_annotated` | Where the image with the boxes is published |

Invalid values or a missing model file prevent startup.

## Tests

```bash
colcon test --packages-select f550_vision && colcon test-result --verbose
```

The unit tests do not need ROS, a simulator or a model.
