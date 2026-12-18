#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PY="${CAR_RL_PYTHON:-python}"
if [[ -n "${ROS_DISTRO:-}" ]]; then
  echo "Use a clean non-ROS shell and an existing compatible RL environment." >&2
  exit 2
fi
if [[ "${1:-}" == ui ]]; then
  shift
  exec "$PY" "$HERE/ui_server.py" --port "${CAR_PORT:-8080}" "$@"
fi
if [[ "${1:-}" == model ]]; then
  shift
  exec "$PY" "$HERE/model_lab.py" "$@"
fi
if [[ "${1:-}" == sil-check ]]; then
  exec "$PY" "$HERE/sil_bridge.py"
fi
if [[ "${1:-}" == doctor ]]; then
  "$PY" -c 'import sys, importlib.util, importlib.metadata as m; print(sys.executable); names=["mujoco","gymnasium","stable-baselines3","numpy","torch"]; print({n: m.version(n) if importlib.util.find_spec(n.replace("-","_")) else "MISSING" for n in names}); sys.exit(any(importlib.util.find_spec(n.replace("-","_")) is None for n in names))'
  "$PY" -m pip check
  exit
fi
"$PY" "$HERE/run.py" "$@"
