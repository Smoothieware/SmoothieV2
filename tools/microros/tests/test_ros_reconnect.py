"""Reconnect deadlines must prevent retry storms and premature backoff reset."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
ROS = ROOT / "Firmware/src/modules/utils/microros"


class RosReconnectTests(unittest.TestCase):
    def test_failure_backoff_stability_jitter_and_overflow(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            executable = Path(directory) / "reconnect"
            source = Path(__file__).parent / "native/ros_reconnect_test.cpp"
            result = subprocess.run(["c++", "-std=c++14", "-Wall", "-Wextra", "-Werror",
                                     "-I", str(ROS), str(source), "-o", str(executable)],
                                    text=True, capture_output=True, check=False)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            result = subprocess.run([str(executable)], text=True, capture_output=True, check=False)
            self.assertEqual(result.returncode, 0, f"reconnect case {result.returncode}: {result.stderr}")
