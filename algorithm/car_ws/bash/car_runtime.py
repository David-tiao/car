"""Bootstrap once, then inherit the verified ROS environment in child processes."""
import os
from pathlib import Path
import sys


def runtime_valid(ws):
    ws = Path(ws).resolve()
    root = ws.parent.parent
    if (os.environ.get('CAR_PROJECT_ROOT') != str(root)
            or os.environ.get('CAR_ROS_WS') != str(ws)
            or os.environ.get('CAR_DEPLOY_INTERNAL') != str(root / 'deploy.sh')):
        return False
    return all(os.environ.get(k) and
               (Path(os.environ[k]) / 'local_setup.bash').is_file()
               for k in ('CAR_MAIN_INSTALL', 'CAR_LIDAR_INSTALL'))


def require_runtime(ws):
    if not runtime_valid(ws):
        raise RuntimeError('ROS environment not managed by deploy.sh; run deploy.sh build/verify')


def enter_runtime(ws, script):
    if runtime_valid(ws):
        return
    deploy = Path(ws).resolve().parent.parent / 'deploy.sh'
    if os.environ.get('CAR_DEPLOY_INTERNAL') == str(deploy):
        raise RuntimeError('Invalid managed ROS environment; run deploy.sh verify')
    os.execvp('bash', ['bash', str(deploy), 'exec', '/usr/bin/python3',
                       str(Path(script).resolve()), *sys.argv[1:]])
