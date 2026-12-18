"""RL routes for the existing Sim2Real server; no ROS or actuator commands."""
import ipaddress
import json
from pathlib import Path
import secrets
from urllib.parse import urlsplit

from mujoco_rl.ui_server import Session
from field_config import load_field

ROOT = Path(__file__).resolve().parent
UI = ROOT / "mujoco_rl/ui"
ASSETS = {
    "/rl": ("index.html", "text/html; charset=utf-8"),
    "/rl/": ("index.html", "text/html; charset=utf-8"),
    "/rl-assets/ui.css": ("ui.css", "text/css; charset=utf-8"),
    "/rl-assets/ui.js": ("ui.js", "text/javascript; charset=utf-8"),
    "/rl-assets/scene3d.js": ("scene3d.js", "text/javascript; charset=utf-8"),
}

class RLMode:
    def __init__(self, root=None):
        self.session = Session(root) if root is not None else None
        self.token = secrets.token_hex(32) if self.session else None

    def close(self):
        if self.session:
            self.session.close()


def _route(handler):
    path = urlsplit(handler.path).path
    return path if path in ASSETS or path.startswith(("/api/rl/", "/rl-assets/")) else None


def _local(handler):
    """Require loopback socket, local Host and same Origin if supplied."""
    try:
        if not ipaddress.ip_address(handler.client_address[0]).is_loopback:
            return False
    except ValueError:
        return False
    hosts = handler.headers.get_all("Host", [])
    if len(hosts) != 1:
        return False
    allowed = {f"{host}:{handler.server.server_port}" for host in
               ("127.0.0.1", "localhost", "car.localhost")}
    if handler.server.server_port == 80:
        allowed.update(("127.0.0.1", "localhost", "car.localhost"))
    if hosts[0] not in allowed:
        return False
    origins = handler.headers.get_all("Origin", [])
    return not origins or origins == ["http://" + hosts[0]]


def _reply(handler, status, payload, mime="application/json; charset=utf-8"):
    body = payload if isinstance(payload, bytes) else json.dumps(payload, ensure_ascii=False).encode()
    handler.send_response(status)
    handler.send_header("Content-Type", mime)
    handler.send_header("Content-Length", str(len(body)))
    handler.send_header("Cache-Control", "no-store")
    handler.send_header("X-Content-Type-Options", "nosniff")
    handler.send_header("Content-Security-Policy",
        "default-src 'self'; style-src 'self' 'unsafe-inline'; script-src 'self'; "
        "object-src 'none'; frame-ancestors 'none'; base-uri 'none'")
    handler.end_headers()
    handler.wfile.write(body)
    return True


def rl_get(handler):
    path = _route(handler)
    if path is None:
        return False
    if not _local(handler):
        return _reply(handler, 403, {"error": "RL is localhost-only"})
    if path in ASSETS:
        filename, mime = ASSETS[path]
        return _reply(handler, 200, (UI / filename).read_bytes(), mime)
    if path == "/api/rl/field":
        zones = load_field()
        return _reply(handler, 200, zones) if zones else _reply(handler, 503, {"error": "Project field unavailable"})
    mode = getattr(handler.server, "rl_mode", None)
    if not mode or not mode.session:
        return _reply(handler, 503, {"error": "RL disabled. Run bash sim2real/mujoco_rl/run.sh ui"})
    session = mode.session
    reads = {
        "/api/rl/status": session.snapshot,
        "/api/rl/stm32": session.stm32_data,
        "/api/rl/model": session.model_data,
        "/api/rl/scene": session.scene_data,
        "/api/rl/replay": lambda: session.scene_data(replay=True),
        "/api/rl/session": lambda: {"token": mode.token},
    }
    if path not in reads:
        return _reply(handler, 404, {"error": "Unknown RL route"})
    return _reply(handler, 200, reads[path]())


def rl_post(handler):
    path = _route(handler)
    if path is None:
        return False
    # Do not leave unconsumed bytes on a rejected HTTP/1.1 connection.
    handler.close_connection = True
    mode = getattr(handler.server, "rl_mode", None)
    if not _local(handler) or handler.headers.get("Origin") != "http://" + handler.headers.get("Host", ""):
        return _reply(handler, 403, {"error": "Invalid local origin"})
    if not mode or not mode.session:
        return _reply(handler, 503, {"error": "RL disabled"})
    tokens = handler.headers.get_all("X-Car-Token", [])
    if len(tokens) != 1 or not secrets.compare_digest(tokens[0].encode(), mode.token.encode()):
        return _reply(handler, 403, {"error": "Invalid session token"})
    if path not in ("/api/rl/start", "/api/rl/stop"):
        return _reply(handler, 404, {"error": "Unknown RL route"})
    try:
        if handler.headers.get("Content-Type", "").split(";", 1)[0].strip().lower() != "application/json":
            raise ValueError("Expected application/json")
        n = int(handler.headers.get("Content-Length", "0"))
        if not 0 < n <= 4096:
            raise ValueError("Invalid payload length")
        def reject_constant(value):
            raise ValueError("Invalid JSON number: " + value)
        data = json.loads(handler.rfile.read(n), parse_constant=reject_constant)
        if not isinstance(data, dict):
            raise ValueError("Expected JSON object")
        if path == "/api/rl/start":
            mode.session.start(data)
        else:
            mode.session.stop()
        return _reply(handler, 200, {"ok": True})
    except (ValueError, OSError) as exc:
        return _reply(handler, 400, {"error": str(exc)})
