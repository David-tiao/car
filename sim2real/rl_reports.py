"""Read-only local experiment catalog; no robot control or arbitrary file access."""
import ipaddress
import json
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

ROOT = Path.home() / "workspace/12_artifacts/Car-linux-RL/rl"
MAX_BYTES = 64 * 1024 * 1024


def catalog(root=ROOT):
    rows = []
    if not root.is_dir():
        return rows
    for folder in root.iterdir():
        if folder.is_symlink() or not folder.is_dir():
            continue
        for path in folder.glob("compare*.json"):
            if path.is_symlink() or not path.is_file():
                continue
            try:
                st = path.stat()
            except OSError:
                continue
            if 0 < st.st_size <= MAX_BYTES:
                rows.append((st.st_mtime_ns, f"{folder.name}/{path.name}", path))
    return sorted(rows, reverse=True)


def read_report(root, report_id):
    path = next((p for _, key, p in catalog(root) if key == report_id), None)
    if path is None:
        raise FileNotFoundError("report not found")
    with path.open("rb") as stream:
        raw = stream.read(MAX_BYTES + 1)
    if len(raw) > MAX_BYTES:
        raise ValueError("report too large")
    payload = json.loads(raw)
    if (not isinstance(payload, dict) or payload.get("schema") != "car-nav-smoke-v0"
            or payload.get("source") != "SIM_SMOKE" or payload.get("real_motion") is not False):
        raise ValueError("not an offline comparison report")
    return payload


def handle(handler, root=ROOT):
    parsed = urlsplit(handler.path)
    if parsed.path not in ("/api/rl/reports", "/api/rl/report"):
        return False
    try:
        peer = ipaddress.ip_address(handler.client_address[0])
        host = urlsplit("//" + handler.headers.get("Host", "")).hostname
        allowed = peer.is_loopback and host in ("localhost", "127.0.0.1", "::1", "car.localhost")
    except ValueError:
        allowed = False
    origin = handler.headers.get("Origin")
    if origin is not None and origin != "http://" + handler.headers.get("Host", ""):
        allowed = False
    if not allowed:
        handler.respond_json(403, {"error": "local access only"})
        return True
    try:
        if parsed.path == "/api/rl/reports":
            handler.respond_json(200, {"reports": [{"id": key, "label": key} for _, key, _ in catalog(root)]})
        else:
            values = parse_qs(parsed.query).get("id", [])
            if len(values) != 1:
                raise ValueError("one report id required")
            handler.respond_json(200, read_report(root, values[0]))
    except FileNotFoundError:
        handler.respond_json(404, {"error": "report not found"})
    except (OSError, ValueError, RecursionError):
        handler.respond_json(400, {"error": "report unavailable or invalid"})
    return True
