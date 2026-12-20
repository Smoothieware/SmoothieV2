"""The ROS session state machine starts, unwinds, backs off and tears down once."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
ROS = ROOT / "Firmware/src/modules/utils/microros"
CASES = ("session_partial_init_unwind", "session_link_up_without_servers",
         "session_repeated_up_no_duplicate", "session_ping_preserves_socket",
         "session_cleanup_failure_quarantines", "session_reconnect_fixture")


class RosSessionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory = tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"])
        cls.executable = Path(cls.directory.name) / "session"
        source = Path(__file__).parent / "native/ros_session_test.cpp"
        cls.build = subprocess.run(["c++", "-std=c++14", "-Wall", "-Wextra", "-Werror",
                                    "-I", str(ROS), str(source), "-o", str(cls.executable)],
                                   text=True, capture_output=True, check=False)

    @classmethod
    def tearDownClass(cls):
        cls.directory.cleanup()

    def test_cases(self):
        self.assertEqual(self.build.returncode, 0, self.build.stdout + self.build.stderr)
        for case in CASES:
            with self.subTest(case=case):
                result = subprocess.run([str(self.executable), case], text=True,
                                        capture_output=True, check=False)
                self.assertEqual(result.returncode, 0, f"{case} {result.returncode}: {result.stderr}")


class RosTaskStartTests(unittest.TestCase):
    def test_cases(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            executable = Path(directory) / "task-start"
            source = Path(__file__).parent / "native/ros_task_start_test.cpp"
            build = subprocess.run(["c++", "-std=c++14", "-Wall", "-Wextra", "-Werror",
                                    "-I", str(ROS), str(source), "-o", str(executable)],
                                   text=True, capture_output=True, check=False)
            self.assertEqual(build.returncode, 0, build.stdout + build.stderr)
            for case in ("task_start_once", "task_creation_failure"):
                with self.subTest(case=case):
                    result = subprocess.run([str(executable), case], text=True,
                                            capture_output=True, check=False)
                    self.assertEqual(result.returncode, 0, f"{case} {result.returncode}")
