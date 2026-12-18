"""Stdlib tests; no simulator packages or hardware required."""
import tempfile
import subprocess
import sys
import time
from unittest.mock import patch
import unittest
from pathlib import Path
from ui_server import Session, read_json
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from server import Handler
from rl_gateway import RLMode
from http.server import ThreadingHTTPServer
from http.client import HTTPConnection
from threading import Thread

class UnifiedHttpTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self.server.rl_mode = RLMode(Path(self.tmp.name))
        self.server.keyboard_autostart_enabled = False
        self.port = self.server.server_port
        self.host = f"car.localhost:{self.port}"
        self.token = self.server.rl_mode.token
        self.thread = Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def tearDown(self):
        self.server.shutdown()
        self.thread.join(timeout=3)
        self.server.server_close()
        self.server.rl_mode.close()
        self.tmp.cleanup()

    def request(self, method, path, *, host=None, origin=None, token=None, data=None):
        conn = HTTPConnection("127.0.0.1", self.port, timeout=3)
        headers = {"Host": host or self.host}
        if origin is not None:
            headers["Origin"] = origin
        if token is not None:
            headers["X-Car-Token"] = token
        try:
            conn.request(method, path, body=data, headers={
                **headers, "Content-Type": "application/json"})
            response = conn.getresponse()
            return response.status, response.read().decode("utf-8")
        finally:
            conn.close()

    def test_shared_server_and_namespaced_routes(self):
        import json
        for page in ("/sim", "/test", "/real", "/keyboard"):
            status, html = self.request("GET", page)
            self.assertEqual(status, 200)
            self.assertIn("mode_router.js", html)
        status, html = self.request("GET", "/rl")
        self.assertEqual(status, 200)
        self.assertIn("/app.css", html)
        self.assertIn("/mode_router.js", html)
        self.assertIn("/studio_theme.css", html)
        self.assertIn("/studio_shell.js", html)
        self.assertIn('data-workspace="mujoco"', html)
        self.assertIn('id="scene"', html)
        self.assertNotIn('id="fieldMap"', html)
        self.assertIn('id="field2d"', html)
        for asset in ("/rl-assets/ui.css", "/rl-assets/ui.js", "/rl-assets/scene3d.js"):
            self.assertEqual(self.request("GET", asset)[0], 200)
        scene = json.loads(self.request("GET", "/api/rl/scene")[1])
        self.assertEqual(scene, {"run": None, "data": None})
        self.assertNotEqual(json.loads(self.request("GET", "/api/scene")[1]), scene)
        self.assertEqual(json.loads(self.request("GET", "/api/rl/status")[1])["state"], "IDLE")
        self.assertEqual(self.request("GET", "/api/session")[0], 404)
        for page in ("/rl_compare.html", "/bluetooth.html"):
            status, html = self.request("GET", page)
            self.assertEqual(status, 200)
            self.assertIn("studio_shell.js", html)
        status, report_catalog = self.request("GET", "/api/rl/reports")
        self.assertEqual(status, 200)
        self.assertIsInstance(json.loads(report_catalog)["reports"], list)
        self.assertEqual(self.request("GET", "/api/rl/reports", host=f"example.com:{self.port}")[0], 403)
        self.assertEqual(self.request("GET", "/api/rl/unknown")[0], 404)
        zones = json.loads(self.request("GET", "/api/rl/field")[1])
        original = Path(__file__).resolve().parents[2]/"algorithm/car_ws/maps/competition_v1/zones.json"
        self.assertEqual(zones, json.loads(original.read_text()))
        self.assertEqual(zones, json.loads(self.request("GET", "/assets/zones.json")[1]))
        status, script = self.request("GET", "/assets/field-config.js")
        self.assertEqual(status, 200)
        self.assertEqual(zones, json.loads(script.removeprefix("window.CarFieldZones=").removesuffix(";")))

    def test_host_origin_and_token_guards(self):
        for host in (self.host, f"127.0.0.1:{self.port}", f"localhost:{self.port}"):
            self.assertEqual(self.request("GET", "/api/rl/session", host=host)[0], 200)
            self.assertEqual(self.request("POST", "/api/rl/stop", host=host,
                origin="http://"+host, token=self.token, data="{}")[0], 200)
        remote = f"example.com:{self.port}"
        self.assertEqual(self.request("GET", "/rl", host=remote)[0], 403)
        self.assertEqual(self.request("GET", "/api/rl/session", origin="http://example.com")[0], 403)
        for origin, token in (("http://example.com", self.token), ("http://"+self.host, "wrong"), (None,self.token)):
            self.assertEqual(self.request("POST", "/api/rl/start", origin=origin, token=token, data='{"mode":"check"}')[0], 403)
        self.assertEqual(self.request("POST", "/api/rl/start", origin="http://"+self.host,
            token=self.token, data='{"mode":"train","steps":1}')[0], 400)
        self.assertEqual(self.server.rl_mode.session.snapshot()["state"], "IDLE")

    def test_disabled_mode_is_read_only(self):
        self.server.rl_mode.close()
        self.server.rl_mode = RLMode()
        self.assertEqual(self.request("GET", "/rl")[0], 200)
        self.assertEqual(self.request("GET", "/api/rl/field")[0], 200)
        self.assertEqual(self.request("GET", "/api/rl/session")[0], 503)
        self.assertEqual(self.request("POST", "/api/rl/start", origin="http://"+self.host,
            token=self.token, data='{"mode":"check"}')[0], 503)

    def test_integrated_worker_start_and_stop(self):
        real_popen = subprocess.Popen
        def worker(cmd, **kwargs):
            self.assertTrue(any(x.endswith("run.py") for x in cmd))
            return real_popen([sys.executable, "-c", "import time; time.sleep(60)"], **kwargs)
        with patch("mujoco_rl.ui_server.subprocess.Popen", side_effect=worker):
            self.assertEqual(self.request("POST", "/api/rl/start", origin="http://"+self.host,
                token=self.token, data='{"mode":"check"}')[0], 200)
            self.assertEqual(self.request("POST", "/api/rl/start", origin="http://"+self.host,
                token=self.token, data='{"mode":"check"}')[0], 400)
        self.assertEqual(self.request("POST", "/api/rl/stop", origin="http://"+self.host,
            token=self.token, data="{}")[0], 200)
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline and self.server.rl_mode.session.snapshot()["state"] != "STOPPED":
            time.sleep(.02)
        self.assertEqual(self.server.rl_mode.session.snapshot()["state"], "STOPPED")

class SessionTest(unittest.TestCase):
    def test_budget_and_policy_rejection(self):
        with tempfile.TemporaryDirectory() as tmp:
            session = Session(Path(tmp))
            try:
                for data in ({"mode":"train","steps":1}, {"mode":"train","seed":True},
                             {"mode":"shell"}, {"mode":"evaluate","policy":"../../x"}):
                    with self.assertRaises(ValueError):
                        session.start(data)
                self.assertEqual(session.snapshot()["state"], "IDLE")
                self.assertEqual(session.snapshot()["runs"], [])
                session.stop()
                self.assertIsNone(read_json(Path(tmp)/"missing.json"))
            finally:
                session.close()

    def test_owned_worker_stop_and_duplicate_start(self):
        with tempfile.TemporaryDirectory() as tmp:
            session = Session(Path(tmp))
            real_popen = subprocess.Popen
            def worker(_cmd, **kwargs):
                return real_popen([sys.executable, "-c", "import time; time.sleep(60)"], **kwargs)
            try:
                with patch("ui_server.subprocess.Popen", side_effect=worker):
                    session.start({"mode":"check"})
                    self.assertEqual(session.snapshot()["state"], "RUNNING")
                    with self.assertRaises(ValueError):
                        session.start({"mode":"check"})
                session.stop()
                deadline = time.monotonic() + 15
                while time.monotonic() < deadline:
                    if session.snapshot()["state"] == "STOPPED":
                        break
                    time.sleep(.05)
                self.assertEqual(session.snapshot()["state"], "STOPPED")
            finally:
                session.close()

    def test_scene_empty_and_demo_mode(self):
        with tempfile.TemporaryDirectory() as tmp:
            session = Session(Path(tmp))
            real_popen = subprocess.Popen
            def worker(cmd, **kwargs):
                self.assertIn("demo", cmd)
                self.assertTrue(any(x.endswith("ui_worker.py") for x in cmd))
                return real_popen([sys.executable, "-c", "pass"], **kwargs)
            try:
                self.assertEqual(session.scene_data(), {"run": None, "data": None})
                with patch("ui_server.subprocess.Popen", side_effect=worker):
                    session.start({"mode": "demo"})
                self.assertIsNotNone(session.scene_data()["run"])
                self.assertIsNone(session.scene_data(replay=True)["data"])
            finally:
                session.close()

    def test_benchmark_requires_policy(self):
        with tempfile.TemporaryDirectory() as tmp:
            session = Session(Path(tmp))
            try:
                with self.assertRaises(ValueError):
                    session.start({"mode":"benchmark"})
                self.assertIsNone(session.snapshot()["benchmark"])
            finally:
                session.close()

    def test_model_jobs_require_local_policy(self):
        with tempfile.TemporaryDirectory() as tmp:
            session = Session(Path(tmp))
            try:
                for mode in ("inspect","infer","export"):
                    with self.assertRaises(ValueError):
                        session.start({"mode":mode,"policy":"../../bad"})
                self.assertIsNone(session.model_data()["data"])
            finally:
                session.close()

    def test_domain_profile_guard(self):
        with tempfile.TemporaryDirectory() as tmp:
            session=Session(Path(tmp))
            try:
                for payload in ({"mode":"train","domain":"invalid"},
                                {"mode":"check","domain":"stress"}):
                    with self.assertRaises(ValueError):
                        session.start(payload)
            finally:
                session.close()

    def test_sil_routing(self):
        with tempfile.TemporaryDirectory() as tmp:
            session=Session(Path(tmp))
            real_popen=subprocess.Popen
            def worker(cmd,**kwargs):
                self.assertTrue(any(x.endswith("sil_worker.py") for x in cmd))
                return real_popen([sys.executable,"-c","pass"],**kwargs)
            try:
                with patch("ui_server.subprocess.Popen",side_effect=worker):
                    session.start({"mode":"sil"})
                self.assertEqual(session.mode,"sil")
            finally:
                session.close()

    def test_instance_lock(self):
        with tempfile.TemporaryDirectory() as tmp:
            session = Session(Path(tmp))
            try:
                with self.assertRaises(BlockingIOError):
                    Session(Path(tmp))
            finally:
                session.close()

if __name__ == "__main__":
    unittest.main()
