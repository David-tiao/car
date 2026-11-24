#!/usr/bin/env bash
# Second terminal: ROS2 /odom -> running car HTTP server.
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# Find the repository even when sim2real is a relative compatibility symlink.
REPO="$(cd -- "$ROOT" && pwd -P)"
while [[ ! -f "$REPO/deploy.sh" || ! -d "$REPO/algorithm/car_ws/src" ]]; do
    [[ "$REPO" != / ]] || { echo '[ERROR] Cannot locate car project root' >&2; exit 1; }
    REPO="$(dirname -- "$REPO")"
done
source "$REPO/algorithm/car_ws/bash/car_runtime.sh"
car_require_runtime "$REPO" "$ROOT/start_ros_bridge.sh" "$@"
exec /usr/bin/python3 "$ROOT/bridges/ros2_odom_bridge.py" "$@"
