"""T09 heater core: literal targets, read-only sensors, waits, autotune; legacy presets unchanged."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
ROS = ROOT / "Firmware/src/modules/utils/microros"


class HeaterCoreTests(unittest.TestCase):
    def test_cases(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            executable = Path(directory) / "heater-core"
            sources = [Path(__file__).parent / "native/heater_core_test.cpp", ROS / "HeaterCore.cpp"]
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
                                    "-Wall", "-Wextra", "-Werror", "-O2", "-c", str(ROS / "HeaterCore.cpp"),
                                    "-o", str(obj)], text=True, capture_output=True, check=False)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
            symbols = subprocess.run(["arm-none-eabi-nm", "-u", str(obj)], text=True, capture_output=True,
                                     check=True).stdout
            for banned in ("malloc", "_Znw", "printf", "puts"):
                self.assertNotIn(banned, symbols)

    def test_preset_after_expansion_limit(self):
        # Legacy G-code (M104/M140 S1, S2) keeps its preset shortcut, applied
        # after the max_temp limit; the ROS path never goes through it.
        source = (ROOT / "Firmware/src/modules/tools/temperaturecontrol/TemperatureControl.cpp").read_text()
        body = source.split("void TemperatureControl::set_desired_temperature(float desired_temperature)", 1)[1]
        body = body.split("\n}\n", 1)[0]
        clamp = body.index("desired_temperature = this->max_temp;")
        self.assertLess(clamp, body.index("desired_temperature = preset1;"))
        self.assertLess(clamp, body.index("desired_temperature = preset2;"))
        binding = (ROS / "HeaterBinding.cpp").read_text()
        self.assertNotIn("set_desired_temperature", binding)
        self.assertNotIn("dispatch", binding)

    def test_autotune_cancel_hook_on_existing_line(self):
        tuner = (ROOT / "Firmware/src/modules/tools/temperaturecontrol/PID_Autotuner.cpp").read_text()
        # A guarded statement folds away at -O0; a hook inside the halt
        # condition left a bool normalization in the debug build.
        self.assertIn("safe_sleep(50); if(microros_hooks::enabled && microros_hooks::tune_cancelled()) {", tuner)
        self.assertIn("        if(temp_control->is_halted()) {\n", tuner)


if __name__ == "__main__":
    unittest.main()
