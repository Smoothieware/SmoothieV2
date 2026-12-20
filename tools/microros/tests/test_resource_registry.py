"""Resource discovery must reject ambiguous or overflowing machine inventories."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
ROS = ROOT / "Firmware/src/modules/utils/microros"
NATIVE = Path(__file__).resolve().parent / "native"


class ResourceRegistryTests(unittest.TestCase):
    def test_bounded_discovery_and_stale_handle_rejection(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            executable = Path(directory) / "resource-registry-test"
            built = subprocess.run(["c++", "-std=c++14", "-Wall", "-Wextra", "-Werror",
                                    "-I", str(ROS), str(ROS / "ResourceRegistry.cpp"),
                                    str(NATIVE / "resource_registry_test.cpp"), "-o", str(executable)],
                                   text=True, capture_output=True, check=False)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
            result = subprocess.run([str(executable)], text=True, capture_output=True, check=False)
            self.assertEqual(result.returncode, 0, f"resource registry case {result.returncode}: {result.stderr}")

    def test_registry_compiles_for_cortex_m7(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            built = subprocess.run(["arm-none-eabi-g++", "-std=gnu++14", "-mcpu=cortex-m7", "-mthumb",
                                    "-mfpu=fpv5-d16", "-mfloat-abi=hard", "-fno-exceptions", "-fno-rtti",
                                    "-Wall", "-Wextra", "-Werror", "-c", str(ROS / "ResourceRegistry.cpp"),
                                    "-o", str(Path(directory) / "registry.o")], text=True, capture_output=True, check=False)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
