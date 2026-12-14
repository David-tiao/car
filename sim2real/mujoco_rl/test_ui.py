"""Stdlib tests; no simulator packages or hardware required."""
import tempfile
import subprocess
import sys
import time
from unittest.mock import patch
import unittest
from pathlib import Path
from ui_server import Session, read_json, handler
from http.server import ThreadingHTTPServer
from http.client import HTTPConnection
from threading import Thread

class HostAliasTest(unittest.TestCase):
    def test_alias_origin_and_token(self):
        with tempfile.TemporaryDirectory() as tmp:
            session=Session(Path(tmp))
            server=ThreadingHTTPServer(("127.0.0.1",0),handler(session,0,"test-token"))
            port=server.server_address[1]
            server.RequestHandlerClass=handler(session,port,"test-token")
            thread=Thread(target=server.serve_forever,daemon=True)
            thread.start()
            def request(method,host,origin=None,token="test-token"):
                conn=HTTPConnection("127.0.0.1",port,timeout=3)
                headers={"Host":host,"X-Car-Token":token}
                if origin is not None:
                    headers["Origin"]=origin
                try:
                    conn.request(method,"/api/session" if method=="GET" else "/api/stop",
                                 body=None if method=="GET" else "{}",headers=headers)
                    response=conn.getresponse()
                    response.read()
                    return response.status
                finally:
                    conn.close()
            try:
                alias=f"car.localhost:{port}"
                fallback=f"127.0.0.1:{port}"
                for host in (alias,fallback):
                    self.assertEqual(request("GET",host),200)
                    self.assertEqual(request("POST",host,"http://"+host),200)
                self.assertEqual(request("GET",f"example.com:{port}"),403)
                self.assertEqual(request("POST",alias,"http://"+fallback),403)
                self.assertEqual(request("POST",alias,"http://"+alias,"wrong"),403)
                self.assertEqual(request("POST",alias),403)
            finally:
                server.shutdown()
                thread.join(timeout=3)
                server.server_close()
                session.close()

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
