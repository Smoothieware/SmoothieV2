"""Session storage must preserve data and recover capacity without a global heap."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
ROS = ROOT / "Firmware/src/modules/utils/microros"
NATIVE = Path(__file__).resolve().parent / "native"


class RosMemoryTests(unittest.TestCase):
    def test_alignment_reallocation_exhaustion_and_reuse(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            executable = Path(directory) / "ros-memory-test"
            built = subprocess.run(["c++", "-std=c++14", "-Wall", "-Wextra", "-Werror",
                                    "-fsanitize=address,undefined", "-I", str(ROS),
                                    str(ROS / "RosMemory.cpp"), str(NATIVE / "ros_memory_test.cpp"),
                                    "-o", str(executable)], text=True, capture_output=True)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
            result = subprocess.run([str(executable)], text=True, capture_output=True)
            self.assertEqual(result.returncode, 0, f"session memory case {result.returncode}: {result.stderr}")

    def test_session_memory_compiles_for_cortex_m7(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            built = subprocess.run(["arm-none-eabi-g++", "-std=gnu++14", "-mcpu=cortex-m7", "-mthumb",
                                    "-mfpu=fpv5-d16", "-mfloat-abi=hard", "-fno-exceptions", "-fno-rtti",
                                    "-Wall", "-Wextra", "-Werror", "-c", str(ROS / "RosMemory.cpp"),
                                    "-o", str(Path(directory) / "memory.o")], text=True, capture_output=True)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
