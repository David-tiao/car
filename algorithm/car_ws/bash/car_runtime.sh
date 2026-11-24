# Shared shell guard for the verified deploy.sh environment (source only).
car_runtime_valid() {
    local root="$1"
    [[ "${CAR_PROJECT_ROOT:-}" == "$root" &&
       "${CAR_ROS_WS:-}" == "$root/algorithm/car_ws" &&
       "${CAR_DEPLOY_INTERNAL:-}" == "$root/deploy.sh" &&
       -n "${CAR_MAIN_INSTALL:-}" && -n "${CAR_LIDAR_INSTALL:-}" &&
       -r "$CAR_MAIN_INSTALL/local_setup.bash" &&
       -r "$CAR_LIDAR_INSTALL/local_setup.bash" ]]
}
car_require_runtime() {
    local root="$1" script="$2"
    shift 2
    if car_runtime_valid "$root"; then return 0; fi
    # Never recurse if deployment returned an invalid environment.
    if [[ "${CAR_DEPLOY_INTERNAL:-}" == "$root/deploy.sh" ]]; then
        echo '[ERROR] Invalid managed ROS environment; run deploy.sh verify.' >&2
        return 1
    fi
    exec bash "$root/deploy.sh" exec bash "$script" "$@"
}
