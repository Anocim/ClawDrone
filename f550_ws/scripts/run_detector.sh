#!/usr/bin/env bash
# =============================================================================
# run_detector.sh - source, repair and launch f550_vision's YOLO detector
# =============================================================================
# USAGE
#   scripts/run_detector.sh [--check] [--no-build] [--env PATH] [--model PATH] [launch args...]
#
#   --check       Only verify the environment; do not install, build or launch.
#   --no-build    Do not rebuild f550_vision when its scripts use another Python.
#   --env PATH    Virtual environment to use (default: $YOLO_ENV or ~/yolo_env).
#   --model PATH  Weights file (default: $MODEL_PATH or models/best.pt).
#   --attach      Detach the camera launch: use the bridge/viewer already running.
#   --with-camera  Start a new camera bridge and viewer even if one is running.
#   Any other argument is forwarded to ros2 launch (e.g. conf_threshold:=0.5).
#
# This is the one-command version of the manual setup documented in
# f550_ws/INSTALL.md and f550_ws/src/f550_vision/README.md. Shared environment
# helpers live in common.sh, together with the bringup launcher.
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
CAMERA_MODE=auto
EXTRA_ARGS=()

usage() {
  sed -n '2,/^set -euo pipefail/p' "$0" | sed '$d'
}

while [ $# -gt 0 ]; do
  case "$1" in
    --check) CHECK_ONLY=1; shift ;;
    --no-build) SKIP_BUILD=1; shift ;;
    --env) ENV_DIR="${2:?missing path after --env}"; shift 2 ;;
    --model) MODEL_PATH="${2:?missing path after --model}"; shift 2 ;;
    --attach) CAMERA_MODE=off; shift ;;
    --with-camera) CAMERA_MODE=on; shift ;;
    -h|--help) usage; exit 0 ;;
    *) EXTRA_ARGS+=("$1"); shift ;;
  esac
done

[ -r "$ROS_SETUP" ] || { echo "ERROR: $ROS_SETUP not found (ROS 2 Humble?)" >&2; exit 1; }
[ -r "$ENV_DIR/bin/activate" ] || {
  echo "ERROR: $ENV_DIR is not a Python environment; run scripts/setup_vision_env.sh first" >&2
  exit 1
}
ENV_DIR="$(cd "$ENV_DIR" && pwd)"
PY="$ENV_DIR/bin/python3"

source_env "$ROS_SETUP"
source_env "$ENV_DIR/bin/activate"
ensure_workspace_sourced "$WS_DIR" "$PY" "$CHECK_ONLY" "$SKIP_BUILD" || exit 1
ensure_detector_env "$PY" "$ENV_DIR" "$WS_DIR" "$CHECK_ONLY" "$SKIP_BUILD" || exit 1

if [ "$CHECK_ONLY" -eq 1 ]; then
  echo "OK: environment ready. Detector: ros2 launch f550_vision detector.launch.py"
  exit 0
fi

# If a bridge or viewer is already running, attach to it instead of starting
# a second one; that viewer will pick up the annotated frames automatically.
if [ "$CAMERA_MODE" = auto ]; then
  NODES="$(ros2 node list 2>/dev/null || true)"
  if printf '%s\n' "$NODES" | grep -qE '^/(camera_viewer_node|camera_down_bridge)$'; then
    CAMERA_MODE=off
  else
    CAMERA_MODE=on
  fi
fi
HAS_START_CAMERA=0
for arg in "${EXTRA_ARGS[@]}"; do
  case "$arg" in
    start_camera:=*) HAS_START_CAMERA=1 ;;
  esac
done
if [ "$HAS_START_CAMERA" -eq 0 ] && [ "$CAMERA_MODE" = off ]; then
  echo '--> Attaching to the camera already running (start_camera:=false)'
  EXTRA_ARGS+=(start_camera:=false)
fi

HAS_MODEL=0
for arg in "${EXTRA_ARGS[@]}"; do
  case "$arg" in
    model_path:=*) HAS_MODEL=1 ;;
  esac
done
if [ "$HAS_MODEL" -eq 0 ]; then
  [ -f "$MODEL_PATH" ] || {
    echo "ERROR: $MODEL_PATH not found; pass --model /abs/best.pt or model_path:=" >&2
    exit 1
  }
  EXTRA_ARGS=("model_path:=$MODEL_PATH" "${EXTRA_ARGS[@]}")
fi

echo "--> ros2 launch f550_vision detector.launch.py ${EXTRA_ARGS[*]}"
exec ros2 launch f550_vision detector.launch.py "${EXTRA_ARGS[@]}"
