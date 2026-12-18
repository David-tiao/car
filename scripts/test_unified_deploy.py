"""Fail-closed compatibility entry check: no real ROS, hardware, or builds."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

REPO = Path(__file__).resolve().parents[1]


class RuntimeTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="car unified ")
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.ws = self.root / "algorithm/car_ws"
        (self.ws / "bash/lib").mkdir(parents=True)
        (self.ws / "src").mkdir()
        shutil.copyfile(REPO / "deploy.sh", self.root / "deploy.sh")
        shutil.copyfile(REPO / "algorithm/car_ws/bash/lib/common.sh",
                        self.ws / "bash/lib/common.sh")
        mock = """#!/usr/bin/env bash
set -eu
printf '%s:%s\\n' "${0##*/}" "$*" >> "$TRACE"
[[ "${MOCK_FAIL:-}" != "${0##*/}:$*" ]]
"""
        for name in ("deploy.sh", "repair_car_ws_lidar.sh"):
            (self.ws / "bash" / name).write_text(mock)
        for directory, name, text in [
            (self.root, "ros.bash", "export ROS_DISTRO=humble\\n"),
            (self.ws / "install", "setup.bash", "export MAIN_FIXTURE=yes\\n"),
            (self.ws / "install_oneclick_lidar", "local_setup.bash", "export LIDAR_FIXTURE=yes\\n"),
        ]:
            directory.mkdir(parents=True, exist_ok=True)
            (directory / name).write_text(text.replace("\\n", "\n"))
        self.trace = self.root / "trace"
        self.trace.touch()
        self.env = dict(os.environ)
        for k in ("CAR_WS", "ROS_DISTRO", "CONDA_PREFIX", "VIRTUAL_ENV"):
            self.env.pop(k, None)
        self.env.update(TRACE=str(self.trace), CAR_ROS_SETUP=str(self.root / "ros.bash"))

    def run_entry(self, *args, **extra):
        return subprocess.run(["bash", str(self.root / "deploy.sh"), *args],
                              env={**self.env, **extra}, cwd="/", capture_output=True,
                              text=True, timeout=10)

    def test_explicit_lifecycle(self):
        for mode in ("doctor", "build", "verify", "test"):
            result = self.run_entry(mode)
            self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.trace.read_text().count(":build\n"), 2)

    def test_exec_existing_verified_only(self):
        cmd = ('test "$MAIN_FIXTURE:$LIDAR_FIXTURE" = yes:yes && '
               'test "$CAR_MAIN_INSTALL" = "$CAR_ROS_WS/install" && '
               'test "$CAR_LIDAR_INSTALL" = "$CAR_ROS_WS/install_oneclick_lidar"')
        result = self.run_entry("exec", "bash", "-c", cmd)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertNotIn(":build", self.trace.read_text())

    def test_verify_failure_blocks_exec(self):
        result = self.run_entry("exec", "touch", str(self.root / "must_not_run"),
                                MOCK_FAIL="repair_car_ws_lidar.sh:verify")
        self.assertNotEqual(result.returncode, 0)
        self.assertFalse((self.root / "must_not_run").exists())
        self.assertNotIn(":build", self.trace.read_text())

    def test_wrong_workspace_and_invalid_args(self):
        self.assertNotEqual(self.run_entry("plan", CAR_WS="/outside").returncode, 0)
        self.assertNotEqual(self.run_entry("exec").returncode, 0)
        self.assertNotEqual(self.run_entry("build", "extra").returncode, 0)
        self.assertEqual(self.trace.read_text(), "")


if __name__ == "__main__":
    unittest.main()
