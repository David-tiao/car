#!/usr/bin/env bash
# Compatibility wrapper: existing desktop shortcut still works, but uses lifecycle manager.
set -Eeuo pipefail
DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd -- "$DIR/.." && pwd)"
if [[ "${AI_SUPERVISOR_CHILD:-}" != "1" ]]; then
    if [[ "${1:-}" == "--check" ]]; then
        exec bash "$ROOT/scripts/ai.sh" doctor --offline
    fi
    if [[ -t 0 ]] && [[ $# -eq 0 ]]; then
        exec bash "$DIR/desktop_start.sh"
    fi
    exec bash "$ROOT/scripts/ai.sh" start "$@"
fi
# Only an owned child of ai_manager may invoke the real pipeline.
WS="$(cd -- "$DIR/../../../" && pwd -P)"
REPO="$(cd -- "$WS/../.." && pwd -P)"
source "$WS/bash/car_runtime.sh"
# The child must inherit ONECLICK_RUN_ID and ONECLICK_ROOT; never re-exec deploy here.
if ! car_runtime_valid "$REPO"; then
    echo '[ERROR] Supervisor child lacks managed ROS environment; stop and restart through ai_manager.' >&2
    exit 1
fi
exec python3 "$DIR/main.py"
