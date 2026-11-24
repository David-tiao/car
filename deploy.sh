#!/usr/bin/env bash
# car: portable ROS 2 build/verification entrypoint (Linux, ROS 2 Humble).
# Place in the repository root. Does not start hardware on its own.
set -e
set -o pipefail

SELF=$(readlink -f -- "${BASH_SOURCE[0]}")
ROOT=$(dirname -- "$SELF")
WS="$ROOT/algorithm/car_ws"
DRIVER="$WS/src/ydlidar_ros2_driver"
ACTION=${1:-doctor}
if [ "$#" -gt 0 ]; then shift; fi

fail() { printf '[ERROR] %s\n' "$*" >&2; exit 1; }
usage() {
    cat <<'HELP'
Usage: bash deploy.sh doctor|build|verify|exec [command ...]
  doctor   Check paths and required tools; show cache location
  build    Build main workspace and separate lidar driver into a fresh cache
  verify   Verify package origins and lidar dynamic libraries
  exec     Run an explicit command in the verified current ROS environment;
           build automatically if this project path has no successful cache
Optional: CAR_ROS_SETUP=/path/to/setup.bash
          CAR_YDLIDAR_SDK_DIR=/path/to/ydlidar_sdk-cmake-config-directory
          XDG_CACHE_HOME=/absolute/cache/location
After editing source, run build explicitly. Old caches are retained.
HELP
}
case "$ACTION" in help|-h|--help) usage; exit 0;; doctor|build|verify|exec) ;; *) usage; exit 2;; esac
[ "$ACTION" != exec ] || [ "$#" -gt 0 ] || fail 'exec requires an explicit command'

# Enter a fresh ROS environment rather than inheriting another workspace.
if [ "${CAR_DEPLOY_BOOTSTRAP:-}" != "$SELF" ]; then
    args=("HOME=$HOME" "USER=${USER:-}" "PATH=/usr/local/bin:/usr/bin:/bin" "LANG=${LANG:-C.UTF-8}"
          "CAR_DEPLOY_INTERNAL=$SELF" "CAR_DEPLOY_BOOTSTRAP=$SELF" "CAR_ROS_SETUP=${CAR_ROS_SETUP:-/opt/ros/humble/setup.bash}"
          "CAR_YDLIDAR_SDK_DIR=${CAR_YDLIDAR_SDK_DIR:-}" "XDG_CACHE_HOME=${XDG_CACHE_HOME:-$HOME/.cache}")
    # Keep selected desktop/session and ROS network settings, not old overlays.
    for key in DISPLAY WAYLAND_DISPLAY XAUTHORITY XDG_RUNTIME_DIR DBUS_SESSION_BUS_ADDRESS TERM ROS_DOMAIN_ID ROS_LOCALHOST_ONLY RMW_IMPLEMENTATION XDG_STATE_HOME CAR_SIM2REAL_ROOT CAR_PORT; do
        if [[ -v $key ]]; then args+=("$key=${!key}"); fi
    done
    exec env -i "${args[@]}" bash --noprofile --norc "$SELF" "$ACTION" "$@"
fi

unset CAR_DEPLOY_BOOTSTRAP  # One-shot guard; nested deploy calls start clean too.
[ -d "$WS/src" ] || fail "Missing workspace: $WS/src"
[ -f "$DRIVER/package.xml" ] || fail "Missing lidar source: $DRIVER"
for tool in ros2 colcon cmake rsync sha256sum realpath flock ldd; do
    # ROS tools may not be on PATH until setup is sourced.
    case "$tool" in ros2|colcon) continue;; esac
    command -v "$tool" >/dev/null || fail "Missing tool: $tool"
done
[ -r "$CAR_ROS_SETUP" ] || fail "ROS setup not found: $CAR_ROS_SETUP"
CAR_ROS_SETUP=$(realpath -e -- "$CAR_ROS_SETUP")
source "$CAR_ROS_SETUP"
[ "${ROS_DISTRO:-}" = humble ] || fail 'This version targets ROS 2 Humble only'
for tool in ros2 colcon; do command -v "$tool" >/dev/null || fail "Missing tool: $tool"; done
if [ -n "$CAR_YDLIDAR_SDK_DIR" ]; then
    CAR_YDLIDAR_SDK_DIR=$(realpath -e -- "$CAR_YDLIDAR_SDK_DIR")
    [ -d "$CAR_YDLIDAR_SDK_DIR" ] || fail 'CAR_YDLIDAR_SDK_DIR must be a directory'
fi
[[ "$XDG_CACHE_HOME" = /* ]] || fail 'XDG_CACHE_HOME must be an absolute path'
KEY=$(printf '%s\0' "$ROOT" "$(uname -m)" "$ROS_DISTRO" "$CAR_ROS_SETUP" "$CAR_YDLIDAR_SDK_DIR" | sha256sum)
KEY=${KEY%% *}
CACHE="$XDG_CACHE_HOME/car/$KEY"

MAIN_PACKAGES=(car_bringup car_debug car_interfaces car_mechanism car_mission car_navigation car_serial_link car_stm32_bridge car_vision car_web_real car_web_sim car_web_test openslam_gmapping slam_gmapping ydlidar)

current_generation() {
    local name
    [ -r "$CACHE/current" ] || return 1
    IFS= read -r name < "$CACHE/current" || return 1
    [[ "$name" =~ ^gen\.[A-Za-z0-9]+$ ]] || return 1
    [ -f "$CACHE/$name/main/install/local_setup.bash" ] || return 1
    [ -f "$CACHE/$name/lidar/install/local_setup.bash" ] || return 1
    printf '%s\n' "$CACHE/$name"
}

load_generation() {
    local gen=$1
    source "$gen/main/install/local_setup.bash"
    source "$gen/lidar/install/local_setup.bash"
}

verify_generation() (
    set -e
    local gen=$1 pkg actual expected binary libs actual_real expected_real
    load_generation "$gen"
    for pkg in "${MAIN_PACKAGES[@]}" ydlidar_ros2_driver; do
        if [ "$pkg" = ydlidar_ros2_driver ]; then
            expected="$gen/lidar/install/$pkg"
        else
            expected="$gen/main/install/$pkg"
        fi
        actual=$(ros2 pkg prefix "$pkg") || fail "Package not found: $pkg"
        actual_real=$(realpath -e -- "$actual") || fail "Invalid package prefix: $actual"
        expected_real=$(realpath -e -- "$expected") || fail "Missing expected package: $expected"
        [ "$actual_real" = "$expected_real" ] || fail "Wrong overlay: $pkg -> $actual"
        printf '[PASS] %s -> %s\n' "$pkg" "$actual"
    done
    binary="$gen/lidar/install/ydlidar_ros2_driver/lib/ydlidar_ros2_driver/ydlidar_ros2_driver_node"
    [ -x "$binary" ] || fail "Missing lidar executable: $binary"
    [ -x "${binary%_node}_client" ] || fail "Missing lidar client"
    libs=$(ldd "$binary") || fail 'ldd failed'
    if grep -q 'not found' <<< "$libs"; then printf '%s\n' "$libs" >&2; fail 'Missing lidar dynamic libraries'; fi
    echo '[PASS] lidar dynamic libraries resolved'
)

build_generation() (
    set -e
    local gen marker
    mkdir -p -- "$CACHE"
    exec 9>"$CACHE/build.lock"
    flock 9
    gen=$(mktemp -d "$CACHE/gen.XXXXXXXX")
    echo "[INFO] Building in $gen"
    mkdir -p "$gen/main" "$gen/lidar/src/ydlidar_ros2_driver" "$gen/colcon_home"
    export COLCON_HOME="$gen/colcon_home"

    # Keep the source COLCON_IGNORE unchanged; copy the independent driver.
    rsync -a --exclude='/COLCON_IGNORE' "$DRIVER/" "$gen/lidar/src/ydlidar_ros2_driver/"
    cd "$gen/main"
    colcon --log-base "$gen/main/log" build --base-paths "$WS/src" \
        --build-base "$gen/main/build" --install-base "$gen/main/install" \
        --executor sequential --event-handlers console_direct+

    cd "$gen/lidar"
    sdk_args=()
    if [ -n "$CAR_YDLIDAR_SDK_DIR" ]; then sdk_args=(--cmake-args "-Dydlidar_sdk_DIR=$CAR_YDLIDAR_SDK_DIR"); fi
    colcon --log-base "$gen/lidar/log" build --base-paths "$gen/lidar/src" \
        --build-base "$gen/lidar/build" --install-base "$gen/lidar/install" \
        --packages-select ydlidar_ros2_driver --executor sequential \
        --event-handlers console_direct+ "${sdk_args[@]}"

    verify_generation "$gen"
    grep -E '^ydlidar_sdk_DIR:' "$gen/lidar/build/ydlidar_ros2_driver/CMakeCache.txt" || true
    # Publish only after both builds and verification succeed.
    marker=$(mktemp "$CACHE/current.XXXXXXXX")
    printf '%s\n' "${gen##*/}" > "$marker"
    mv -T -- "$marker" "$CACHE/current"
    echo "[PASS] Active generation: $gen"
)

case "$ACTION" in
    doctor)
        printf 'Project: %s\nROS: %s\nArchitecture: %s\nCache: %s\n' "$ROOT" "$ROS_DISTRO" "$(uname -m)" "$CACHE"
        printf 'SDK override: %s\n' "${CAR_YDLIDAR_SDK_DIR:-automatic CMake discovery}"
        mkdir -p "$CACHE/doctor-log"
        colcon --log-base "$CACHE/doctor-log" list --base-paths "$WS/src"
        if gen=$(current_generation); then printf 'Active generation: %s\n' "$gen"; else echo 'No successful cache for this path; run build.'; fi
        ;;
    build) build_generation ;;
    verify)
        gen=$(current_generation) || fail 'No successful cache; run build first'
        verify_generation "$gen"
        ;;
    exec)
        if ! gen=$(current_generation); then
            echo '[INFO] No successful cache for this project path; building.'
            build_generation
            gen=$(current_generation) || fail 'No successful cache after build'
        fi
        verify_generation "$gen"
        load_generation "$gen"
        export CAR_PROJECT_ROOT="$ROOT" CAR_ROS_WS="$WS" CAR_MAIN_INSTALL="$gen/main/install" CAR_LIDAR_INSTALL="$gen/lidar/install"
        cd "$ROOT"
        exec "$@"
        ;;
esac
