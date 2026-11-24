#!/usr/bin/env bash
# Rebuild through the single managed deployment entry; no hardware is started.
set -Eeuo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
REPO="$(cd -- "$HERE/../../.." && pwd -P)"
if (( $# )); then echo 'Usage: repair_car_ws_lidar.sh (no arguments)' >&2; exit 2; fi
exec bash "$REPO/deploy.sh" build
