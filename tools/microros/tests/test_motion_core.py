"""T07 motion adapter core: SI conversion, validation, segmentation, fences, hold/stop, homing."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
ROS = ROOT / "Firmware/src/modules/utils/microros"


class MotionCoreTests(unittest.TestCase):
    def test_cases(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            executable = Path(directory) / "motion-core"
            sources = [Path(__file__).parent / "native/motion_core_test.cpp", ROS / "MotionCore.cpp"]
            build = subprocess.run(["c++", "-std=c++14", "-Wall", "-Wextra", "-Werror", "-I", str(ROS),
                                    *map(str, sources), "-o", str(executable)],
                                   text=True, capture_output=True, check=False)
            self.assertEqual(build.returncode, 0, build.stdout + build.stderr)
            result = subprocess.run([str(executable)], text=True, capture_output=True, check=False)
            print(result.stdout.strip())
            self.assertEqual(result.returncode, 0, result.stderr)

    def test_core_compiles_for_cortex_m7(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            obj = Path(directory) / "m.o"
            built = subprocess.run(["arm-none-eabi-g++", "-std=gnu++14", "-mcpu=cortex-m7", "-mthumb",
                                    "-mfpu=fpv5-d16", "-mfloat-abi=hard", "-fno-exceptions", "-fno-rtti",
                                    "-Wall", "-Wextra", "-Werror", "-O2", "-c", str(ROS / "MotionCore.cpp"),
                                    "-o", str(obj)], text=True, capture_output=True, check=False)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
            symbols = subprocess.run(["arm-none-eabi-nm", "-u", str(obj)], text=True, capture_output=True,
                                     check=True).stdout
            for banned in ("malloc", "_Znw", "printf", "puts"):
                self.assertNotIn(banned, symbols)


if __name__ == "__main__":
    unittest.main()
