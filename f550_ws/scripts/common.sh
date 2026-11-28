#!/usr/bin/env bash
# =============================================================================
# common.sh - shared environment helpers for the ClawDrone launch scripts
# =============================================================================
# Sourced by run_detector.sh and run_bringup.sh.  It keeps the ROS/venv/source
# order, the packaging fix and the detector console-script repair in one place.
# =============================================================================

common_workspace_dir() {
  cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd
}

source_env() {
  # ROS 2 and colcon setup scripts reference optional variables before they
  # are defined, so they cannot be sourced with `set -u` enabled.
  set +u
  # shellcheck source=/dev/null
  source "$1"
  set -u
}

ensure_workspace_sourced() {
  local workspace="$1"
  local python="$2"
  local check_only="$3"
  local skip_build="$4"

  if [ -r "$workspace/install/setup.bash" ]; then
    source_env "$workspace/install/setup.bash"
    echo "OK: workspace sourced from $workspace/install/setup.bash"
    return 0
  fi

  if [ "$check_only" -eq 1 ]; then
    echo "MISSING: $workspace/install/setup.bash (build the workspace)"
    return 0
  fi
  if [ "$skip_build" -eq 1 ]; then
    echo "ERROR: workspace is not built and --no-build was requested" >&2
    return 1
  fi

  echo "--> Building the workspace with $python"
  (cd "$workspace" && "$python" -m colcon build --symlink-install) || return 1
  source_env "$workspace/install/setup.bash"
}

ensure_detector_env() {
  local python="$1"
  local env_dir="$2"
  local workspace="$3"
  local check_only="$4"
  local skip_build="$5"

  # setuptools 78+ calls canonicalize_version(strip_trailing_zero=...).
  # Ubuntu 22.04 ships packaging 21.3, where that call raises TypeError.
  local packaging_check
  packaging_check='from packaging.utils import canonicalize_version; canonicalize_version("1.0.0", strip_trailing_zero=False)'
  if ! "$python" -c "$packaging_check" >/dev/null 2>&1; then
    if [ "$check_only" -eq 1 ]; then
      echo "MISSING: packaging>=24.2 in $env_dir"
    else
      echo "--> Upgrading packaging in $env_dir"
      "$python" -m pip install --upgrade 'packaging>=24.2' || return 1
    fi
  else
    echo "OK: packaging in $env_dir is compatible with setuptools"
  fi

  "$python" -c 'import ultralytics' >/dev/null 2>&1 || {
    echo "ERROR: ultralytics is not installed in $python; run scripts/setup_vision_env.sh" >&2
    return 1
  }
  echo "OK: ultralytics is importable from $python"

  local node="$workspace/install/f550_vision/lib/f550_vision/ball_detector"
  local venv_python
  venv_python="$("$python" -c 'import sys; print(sys.executable)')"
  if [ -r "$node" ]; then
    local shebang
    shebang="$(head -n 1 "$node")"
    if [ "$shebang" != "#!$venv_python" ]; then
      echo "NOTE: $node uses $shebang; detector.launch.py runs $venv_python when VIRTUAL_ENV is active"
      if [ "$check_only" -eq 0 ] && [ "$skip_build" -eq 0 ]; then
        echo "--> Rebuilding f550_vision with $venv_python"
        (cd "$workspace" && "$python" -m colcon build --symlink-install --packages-select f550_vision) || return 1
        source_env "$workspace/install/setup.bash"
      fi
    else
      echo "OK: console scripts use $venv_python"
    fi
  fi
}
