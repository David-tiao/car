"""Stdlib tests; no simulator packages or hardware required."""
import tempfile
import unittest
from pathlib import Path
from ui_server import Session, read_json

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
