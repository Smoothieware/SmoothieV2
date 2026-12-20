"""Unsafe ROS policy input must fail closed before it can control a machine."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
ROS = ROOT / "Firmware/src/modules/utils/microros"
NATIVE = Path(__file__).resolve().parent / "native"


class RosConfigurationTests(unittest.TestCase):
    def test_parser_compiles_for_cortex_m7(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            result = subprocess.run(["arm-none-eabi-g++", "-std=gnu++14", "-mcpu=cortex-m7", "-mthumb",
                                     "-mfpu=fpv5-d16", "-mfloat-abi=hard", "-fno-exceptions", "-fno-rtti",
                                     "-Wall", "-Wextra", "-Werror", "-c", str(ROS / "RosConfiguration.cpp"),
                                     "-o", str(Path(directory) / "configuration.o")],
                                    text=True, capture_output=True, check=False)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_disabled_default_and_invalid_policy_rejection(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            executable = Path(directory) / "configuration-test"
            result = subprocess.run(["c++", "-std=c++14", "-Wall", "-Wextra", "-Werror",
                                     "-I", str(ROS), str(ROS / "RosConfiguration.cpp"),
                                     str(NATIVE / "ros_configuration_test.cpp"), "-o", str(executable)],
                                    text=True, capture_output=True, check=False)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            result = subprocess.run([str(executable)], text=True, capture_output=True, check=False)
            self.assertEqual(result.returncode, 0, f"configuration case {result.returncode}: {result.stderr}")
