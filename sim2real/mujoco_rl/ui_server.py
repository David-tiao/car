"""Local-only training console; stdlib HTTP and one owned worker process."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import re
import secrets
import signal
import subprocess
import sys
import threading
import time
from policy_contract import vector
from domain_config import validate_profile
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = Path(__file__).resolve().parent
RUN_ID = re.compile(r"run-[0-9a-f]{16}")

def read_json(path):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None

class Session:
    def __init__(self, root):
        self.root = root.resolve()
        self.root.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.lockfile = (self.root/".ui.lock").open("a")
        try:
            fcntl.flock(self.lockfile, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            self.lockfile.close()
            raise
        self.lock = threading.RLock()
        self.process = None
        self.directory = None
        self.log = None
        self.mode = None
        self.state = "IDLE"
        self.started = None

    def refresh(self):
        if self.process is not None and self.process.poll() is not None:
            code = self.process.returncode
            self.state = "STOPPED" if self.state == "STOPPING" else ("COMPLETE" if code == 0 else "FAILED")
            self.log.close()
            self.process = None

    def policy(self, run_id):
        if not isinstance(run_id, str) or not RUN_ID.fullmatch(run_id):
            raise ValueError("Select a completed local training run")
        path = self.root/run_id/"policy.zip"
        if path.resolve() != path or not path.is_file() or not (path.parent/"result.json").is_file():
            raise ValueError("Policy unavailable")
        return path

    def start(self, payload):
        with self.lock:
            self.refresh()
            if self.process is not None:
                raise ValueError("A worker is already active")
            mode = payload.get("mode")
            if mode not in ("train", "evaluate", "view", "check", "demo", "benchmark", "inspect", "infer", "export", "sil"):
                raise ValueError("Unknown mode")
            steps, seed, episodes = (payload.get("steps", 300000), payload.get("seed", 42),
                                     payload.get("episodes", 100))
            if any(type(x) is not int for x in (steps, seed, episodes)) or not (
                2048 <= steps <= 1000000 and 0 <= seed <= 2147483500 and 1 <= episodes <= 100):
                raise ValueError("Invalid training budget, seed or episode count")
            policy = None
            if mode in ("evaluate", "benchmark", "inspect", "infer", "export") or (mode in ("view", "demo", "sil") and payload.get("policy")):
                policy = self.policy(payload.get("policy"))
            if mode in ("evaluate", "benchmark"):
                prior = read_json(policy.parent/"config.json") or {}
                trained_seed = prior.get("seed")
                if isinstance(trained_seed, int) and seed <= trained_seed < seed + episodes:
                    raise ValueError("Evaluation seed range overlaps training seed")
            observation = vector(payload.get("observation"), 19) if mode == "infer" else None
            profile = validate_profile(payload.get("domain","nominal"))
            if mode not in ("train","demo","evaluate") and profile != "nominal":
                raise ValueError("Domain profile only applies to train/demo/evaluate")
            directory = self.root/("run-"+secrets.token_hex(8))
            directory.mkdir(mode=0o700)
            (directory/"config.json").write_text(json.dumps({"mode": mode, "steps": steps,
                "seed": seed, "episodes": episodes, "policy": payload.get("policy"),
                "python": sys.executable, "observation": observation, "domain":profile}, indent=2), encoding="utf-8")
            if mode in ("inspect", "infer", "export"):
                cmd = [sys.executable, "-u", str(HERE/"model_lab.py"), mode, "--directory", str(directory)]
                if observation is not None:
                    cmd.extend(["--observation", json.dumps(observation)])
            elif mode == "sil":
                cmd = [sys.executable, "-u", str(HERE/"sil_worker.py"), "--directory", str(directory), "--seed", str(seed)]
            elif mode in ("train", "evaluate", "demo", "benchmark"):
                cmd = [sys.executable, "-u", str(HERE/"ui_worker.py"), mode,
                       "--directory", str(directory), "--steps", str(steps),
                       "--seed", str(seed), "--episodes", str(episodes), "--domain", profile]
            else:
                cmd = [sys.executable, "-u", str(HERE/"run.py"), mode, "--seed", str(seed)]
            if policy:
                cmd.extend(["--model", str(policy)])
            log = (directory/"worker.log").open("wb")
            try:
                process = subprocess.Popen(cmd, cwd=HERE, stdout=log, stderr=subprocess.STDOUT,
                    start_new_session=True, env={**os.environ, "OMP_NUM_THREADS": "2",
                                                   "MKL_NUM_THREADS": "2"})
            except Exception:
                log.close()
                raise
            self.process, self.directory, self.log = process, directory, log
            self.mode, self.state, self.started = mode, "RUNNING", time.monotonic()

    def stop(self):
        with self.lock:
            self.refresh()
            if self.process is None or self.state == "STOPPING":
                return
            self.state = "STOPPING"
            process = self.process
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            threading.Thread(target=self.reap, args=(process,), daemon=True).start()

    def reap(self, process):
        try:
            process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            with self.lock:
                if self.process is process and process.poll() is None:
                    try:
                        os.killpg(process.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
            process.wait(timeout=5)

    def snapshot(self):
        with self.lock:
            self.refresh()
            runs = []
            for p in sorted(self.root.glob("run-*"), key=lambda p: p.stat().st_mtime, reverse=True)[:100]:
                if p.is_symlink() or not p.is_dir():
                    continue
                config = read_json(p/"config.json")
                if config:
                    runs.append({"id": p.name, "config": config,
                                 "policy": (p/"policy.zip").is_file() and (p/"result.json").is_file(),
                                 "evaluation": read_json(p/"evaluation.json"),
                                 "benchmark": read_json(p/"benchmark.json")})
            result = {"state": self.state, "mode": self.mode, "runs": runs,
                      "run": self.directory.name if self.directory else None,
                      "elapsed": round(time.monotonic()-self.started, 1) if self.process else None,
                      "telemetry": None, "evaluation": None, "benchmark": None, "domain_demo":None, "log": ""}
            if self.directory:
                result["telemetry"] = read_json(self.directory/"telemetry.json")
                result["evaluation"] = read_json(self.directory/"evaluation.json")
                result["benchmark"] = read_json(self.directory/"benchmark.json")
                result["domain_demo"] = read_json(self.directory/"domain_demo.json")
                with (self.directory/"worker.log").open("rb") as f:
                    f.seek(max(0, f.seek(0, 2)-16000))
                    result["log"] = f.read().decode("utf-8", errors="replace")
            return result

    def stm32_data(self):
        with self.lock:
            self.refresh()
            value = read_json(self.directory/"stm32_trace.json") if self.directory else None
            return {"run": self.directory.name if self.directory else None, "data": value}

    def model_data(self):
        with self.lock:
            self.refresh()
            value = read_json(self.directory/"model_report.json") if self.directory else None
            return {"run": self.directory.name if self.directory else None, "state": self.state, "data": value}

    def scene_data(self, replay=False):
        with self.lock:
            self.refresh()
            name = "replay.json" if replay else "scene.json"
            value = read_json(self.directory/name) if self.directory else None
            return {"run": self.directory.name if self.directory else None, "data": value}

    def close(self):
        self.stop()
        with self.lock:
            p = self.process
        if p:
            self.reap(p)
        with self.lock:
            self.refresh()
        self.lockfile.close()

LOCAL_HOSTS = ("car.localhost", "127.0.0.1")

def handler(session, port, token):
    allowed_hosts = {f"{name}:{port}" for name in LOCAL_HOSTS}
    class Handler(BaseHTTPRequestHandler):
        def reply(self, code, body, mime="application/json"):
            if not isinstance(body, bytes):
                body = json.dumps(body, ensure_ascii=False).encode()
            self.send_response(code)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Security-Policy", "default-src 'self'; style-src 'self'; script-src 'self'; object-src 'none'; frame-ancestors 'none'")
            self.end_headers()
            self.wfile.write(body)

        def valid_host(self):
            return self.headers.get("Host") in allowed_hosts

        def do_GET(self):
            if not self.valid_host():
                return self.reply(403, {"error": "Local console only"})
            if self.path == "/api/field":
                # Canonical installed V5 project map, not an arbitrary file endpoint.
                zones = read_json(HERE.parents[1]/"algorithm/car_ws/maps/competition_v1/zones.json")
                if zones is None:
                    return self.reply(503, {"error": "Project field map unavailable"})
                return self.reply(200, zones)
            if self.path == "/api/status":
                return self.reply(200, session.snapshot())
            if self.path == "/api/stm32":
                return self.reply(200, session.stm32_data())
            if self.path == "/api/model":
                return self.reply(200, session.model_data())
            if self.path == "/api/scene":
                return self.reply(200, session.scene_data())
            if self.path == "/api/replay":
                return self.reply(200, session.scene_data(replay=True))
            if self.path == "/api/session":
                return self.reply(200, {"token": token})
            assets = {"/": ("index.html", "text/html; charset=utf-8"),
                      "/ui.css": ("ui.css", "text/css"),
                      "/ui.js": ("ui.js", "text/javascript"),
                      "/scene3d.js": ("scene3d.js", "text/javascript")}
            if self.path not in assets:
                return self.reply(404, {"error": "Not found"})
            name, mime = assets[self.path]
            self.reply(200, (HERE/"ui"/name).read_bytes(), mime)

        def do_POST(self):
            if (not self.valid_host() or self.headers.get("Origin") != f"http://{self.headers.get('Host')}"
                    or self.headers.get("X-Car-Token") != token):
                return self.reply(403, {"error": "Invalid local session"})
            try:
                n = int(self.headers.get("Content-Length", "0"))
                if not 0 < n <= 4096:
                    raise ValueError("Invalid payload length")
                data = json.loads(self.rfile.read(n))
                if not isinstance(data, dict):
                    raise ValueError("Expected JSON object")
                if self.path == "/api/start":
                    session.start(data)
                elif self.path == "/api/stop":
                    session.stop()
                else:
                    return self.reply(404, {"error": "Not found"})
                self.reply(200, {"ok": True})
            except (ValueError, OSError) as exc:
                self.reply(400, {"error": str(exc)})
    return Handler

def main():
    p = argparse.ArgumentParser()
    p.add_argument("--port", type=int, default=8765)
    p.add_argument("--out", type=Path, default=Path.home()/".local/state/car/mujoco_ui")
    a = p.parse_args()
    if not 1024 <= a.port <= 65535:
        p.error("Invalid port")
    session = Session(a.out)
    server = None
    def interrupt(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    try:
        server = ThreadingHTTPServer(("127.0.0.1", a.port), handler(session, a.port, secrets.token_hex(32)))
        print(f"CAR RL UI: http://car.localhost:{a.port}/ (Ctrl+C to stop)", flush=True)
        print(f"Local fallback: http://127.0.0.1:{a.port}/", flush=True)
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if server:
            server.server_close()
        session.close()

if __name__ == "__main__":
    main()
