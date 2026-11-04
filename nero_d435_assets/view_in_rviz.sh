#!/usr/bin/env bash
set -euo pipefail
asset_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
review_ws="$(dirname -- "$(dirname -- "$asset_dir")")/model_assets_review_ws"
export NERO_ROS_DOMAIN_ID="${NERO_ROS_DOMAIN_ID:-88}"
export ROS_DOMAIN_ID="$NERO_ROS_DOMAIN_ID"
export PYTHONNOUSERSITE=1
ros_helper="$(dirname -- "$(dirname -- "$asset_dir")")/bin/nero-ros"
if [[ -x "$ros_helper" ]]; then
  exec "$ros_helper" base bash -c '
    if [[ -f "$1/install/setup.bash" ]]; then source "$1/install/setup.bash"; fi
    exec ros2 launch "$2/launch/display.launch.py" "${@:3}"
  ' bash "$review_ws" "$asset_dir" "$@"
fi
ros_setup="${NERO_ROS_SETUP:-/opt/ros/${ROS_DISTRO:-humble}/setup.bash}"
if [[ -f "$ros_setup" ]]; then
  set +u
  source "$ros_setup"
  set -u
fi
if ! command -v ros2 >/dev/null; then
  echo "Source your ROS 2 installation, or set NERO_ROS_SETUP to its setup.bash." >&2
  exit 1
fi
exec ros2 launch "$asset_dir/launch/display.launch.py" "$@"
