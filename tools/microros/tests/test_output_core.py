"""T11 output core: kinds, bounds, OFF, local-rule ownership."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
ROS = ROOT / "Firmware/src/modules/utils/microros"


class OutputCoreTests(unittest.TestCase):
    def test_cases(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            executable = Path(directory) / "output-core"
            sources = [Path(__file__).parent / "native/output_core_test.cpp", ROS / "OutputCore.cpp"]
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
                                    "-Wall", "-Wextra", "-Werror", "-O2", "-c", str(ROS / "OutputCore.cpp"),
                                    "-o", str(obj)], text=True, capture_output=True, check=False)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
            symbols = subprocess.run(["arm-none-eabi-nm", "-u", str(obj)], text=True, capture_output=True,
                                     check=True).stdout
            for banned in ("malloc", "_Znw", "printf", "puts"):
                self.assertNotIn(banned, symbols)

    def test_switch_set_value_state_hook(self):
        # Legacy set-value on a hardware-PWM switch computed (x != x), always
        # false; micro-ROS builds report the real state on the same line.
        source = (ROOT / "Firmware/src/modules/tools/switch/Switch.cpp").read_text()
        line = next(l for l in source.splitlines() if "ROUND2DP(switch_value) != ROUND2DP(switch_value)" in l)
        self.assertIn("if(microros_hooks::enabled) switch_state = (switch_value > 0.0001F);", line)
        header = (ROOT / "Firmware/src/modules/tools/switch/Switch.h").read_text()
        self.assertIn("friend class OutputBinding;", header)
        for path in ("tools/switch/Switch.h", "utils/killbutton/KillButton.h",
                     "tools/filamentdetector/FilamentDetector.h"):
            text = (ROOT / "Firmware/src/modules" / path).read_text()
            self.assertIn("friend class InputBinding;", text, path)


if __name__ == "__main__":
    unittest.main()
