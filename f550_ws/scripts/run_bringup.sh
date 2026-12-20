#!/usr/bin/env bash
# =============================================================================
# run_bringup.sh - build, source and launch the F550 ROS 2 bringup stack
# =============================================================================
# USAGE
#   scripts/run_bringup.sh [options] [launch args...]
#
#   --check            Only report environment problems; do not build or launch.
#   --no-build         Skip colcon build and use the existing install space.
#   --env PATH         YOLO virtual environment (default: $YOLO_ENV or ~/yolo_env).
#   --model PATH       YOLO weights (default: $MODEL_PATH or models/best.pt).
#   --variant NAME     Installed variant folder, e.g. f550 or
#                      f550_mono_cam_down.
#   --detector         Start YOLO and publish annotated camera frames.
#   --initial-mode M   offboard (default), ball_retriever, emergency or
#                      emergency_hold.
#   --camera           Force the camera bridge on (needs a camera variant).
#   --no-camera        Force the camera bridge off.
#   --no-control       Do not start the offboard and ball-retriever nodes.
#   --no-safety        Do not start the safety arbiter (requires --no-control).
#   --no-telemetry     Do not start the telemetry monitor.
#   --no-viewer        Do not open the camera viewer.
#   --no-window        Keep the viewer headless (FPS logs only).
#   -h, --help         Show this help.
#
#   Any other argument is forwarded to ros2 launch, e.g. drop_x:=5.0.
#   PX4 SITL, Gazebo and MicroXRCEAgent must already be running.
# =============================================================================
set -euo pipefail

# shellcheck source=common.sh
source "$(dirname "${BASH_SOURCE[0]}")/common.sh"

WS_DIR="$(common_workspace_dir)"
ENV_DIR="${YOLO_ENV:-$HOME/yolo_env}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
MODEL_PATH="${MODEL_PATH:-$WS_DIR/models/best.pt}"
CHECK_ONLY=0
SKIP_BUILD=0
DETECTOR=0
ARGS=()

usage() {
  sed -n '2,/^set -euo pipefail/p' "$0" | sed '$d'
}

set_launch_arg() {
  local name="$1"
  local value="$2"
  local cleaned=()
  local arg
  for arg in "${ARGS[@]}"; do
    [[ "$arg" == "$name:="* ]] || cleaned+=("$arg")
  done
  ARGS=("${cleaned[@]}")
  ARGS+=("$name:=$value")
}

has_launch_arg() {
  local prefix="$1:="
  local arg
  for arg in "${ARGS[@]}"; do
    [[ "$arg" == "$prefix"* ]] && return 0
  done
  return 1
}

while [ $# -gt 0 ]; do
  case "$1" in
    --check) CHECK_ONLY=1; shift ;;
    --no-build) SKIP_BUILD=1; shift ;;
    --env) ENV_DIR="${2:?missing path after --env}"; shift 2 ;;
    --model|--model-path) MODEL_PATH="${2:?missing path after --model}"; shift 2 ;;
    --variant) set_launch_arg variant "$2"; shift 2 ;;
    --detector) DETECTOR=1; set_launch_arg detector true; shift ;;
    --initial-mode) set_launch_arg initial_mode "$2"; shift 2 ;;
    --camera) set_launch_arg camera true; shift ;;
    --no-camera) set_launch_arg camera false; shift ;;
    --no-control) set_launch_arg control false; shift ;;
    --no-safety) set_launch_arg safety false; shift ;;
    --no-telemetry) set_launch_arg telemetry false; shift ;;
    --no-viewer) set_launch_arg viewer false; shift ;;
    --no-window) set_launch_arg show_window false; shift ;;
    -h|--help) usage; exit 0 ;;
    *) ARGS+=("$1"); shift ;;
  esac
done

# An explicit detector:=true on the command line also needs the YOLO venv.
for arg in "${ARGS[@]}"; do
  case "$arg" in
    detector:=true) DETECTOR=1 ;;
  esac
done

[ -r "$ROS_SETUP" ] || {
  echo "ERROR: $ROS_SETUP not found (ROS 2 Humble?)" >&2
  exit 1
}

PY="$(command -v python3)"
if [ "$DETECTOR" -eq 1 ]; then
  [ -r "$ENV_DIR/bin/activate" ] || {
    echo "ERROR: $ENV_DIR is not a Python environment; run scripts/setup_vision_env.sh first" >&2
    exit 1
  }
  ENV_DIR="$(cd "$ENV_DIR" && pwd)"
  PY="$ENV_DIR/bin/python3"
fi

source_env "$ROS_SETUP"
if [ "$DETECTOR" -eq 1 ]; then
  source_env "$ENV_DIR/bin/activate"
fi

if [ "$CHECK_ONLY" -eq 1 ]; then
  ensure_workspace_sourced "$WS_DIR" "$PY" 1 1
  if [ "$DETECTOR" -eq 1 ]; then
    ensure_detector_env "$PY" "$ENV_DIR" "$WS_DIR" 1 1 || exit 1
  fi
  echo 'OK: environment ready. Example:'
  echo "  scripts/run_bringup.sh ${ARGS[*]}"
  exit 0
fi

if [ "$SKIP_BUILD" -eq 1 ]; then
  ensure_workspace_sourced "$WS_DIR" "$PY" 0 1 || exit 1
else
  echo "--> Building f550_bringup and its dependencies with $PY"
  (cd "$WS_DIR" && "$PY" -m colcon build --symlink-install \
      --packages-up-to f550_bringup)
  source_env "$WS_DIR/install/setup.bash"
fi

if [ "$DETECTOR" -eq 1 ]; then
  ensure_detector_env "$PY" "$ENV_DIR" "$WS_DIR" 0 "$SKIP_BUILD" || exit 1

  if ! has_launch_arg model_path; then
    if [ ! -f "$MODEL_PATH" ] && [ ! -d "$MODEL_PATH" ]; then
      echo "ERROR: $MODEL_PATH not found; pass --model with a valid file or directory" >&2
      exit 1
    fi
    ARGS+=("model_path:=$MODEL_PATH")
  fi
fi

echo "--> ros2 launch f550_bringup bringup.launch.py ${ARGS[*]}"
exec ros2 launch f550_bringup bringup.launch.py "${ARGS[@]}"
