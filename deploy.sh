#!/usr/bin/env bash
# Compatibility entry for the existing native deployment and separate lidar build.
# No implicit build/install, hardware start, or artifact deletion.
set -Eeuo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
WS="$ROOT/algorithm/car_ws"
if [[ -n "${CAR_WS:-}" && "$(realpath -m -- "$CAR_WS")" != "$WS" ]]; then
  echo '[ERROR] CAR_WS refers to another checkout; use this repository only.' >&2; exit 2
fi
export CAR_WS="$WS"
source "$WS/bash/lib/common.sh"
car_check_workspace
action="${1:-doctor}"
(( $# == 0 )) || shift
usage() { echo 'Usage: bash deploy.sh plan|doctor|build|verify|test|exec [command ...]'; }
case "$action" in
  -h|--help|help) usage; exit 0 ;;
  exec) (( $# > 0 )) || { usage >&2; exit 2; } ;;
  plan|doctor|build|verify|test) (( $# == 0 )) || { usage >&2; exit 2; } ;;
  *) usage >&2; exit 2 ;;
esac
core="$WS/bash/deploy.sh"
lidar="$WS/bash/repair_car_ws_lidar.sh"
case "$action" in
  plan) exec bash "$core" plan ;;
  doctor) bash "$core" doctor; exec bash "$lidar" doctor ;;
  build) bash "$core" build; exec bash "$lidar" build ;;
  verify) bash "$core" verify; exec bash "$lidar" verify ;;
  test) bash "$core" test; exec bash "$lidar" verify ;;
  exec)
    # Start only from already verified native artifacts. Build remains explicit.
    bash "$core" verify
    bash "$lidar" verify
    car_source_ros_base
    car_source_setup "$WS/install/setup.bash"
    car_source_setup "$WS/install_oneclick_lidar/local_setup.bash"
    export CAR_PROJECT_ROOT="$ROOT" CAR_ROS_WS="$WS" CAR_DEPLOY_INTERNAL="$ROOT/deploy.sh"
    export CAR_MAIN_INSTALL="$WS/install" CAR_LIDAR_INSTALL="$WS/install_oneclick_lidar"
    export CAR_ROS_SETUP
    cd "$ROOT"
    exec "$@"
    ;;
esac
