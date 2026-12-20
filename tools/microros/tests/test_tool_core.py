"""T12 tool core: factors, retract, selection, laser power, cycles."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
ROS = ROOT / "Firmware/src/modules/utils/microros"


class ToolCoreTests(unittest.TestCase):
    def test_cases(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            executable = Path(directory) / "tool-core"
            sources = [Path(__file__).parent / "native/tool_core_test.cpp", ROS / "ToolCore.cpp"]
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
                                    "-Wall", "-Wextra", "-Werror", "-O2", "-c", str(ROS / "ToolCore.cpp"),
                                    "-o", str(obj)], text=True, capture_output=True, check=False)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
            symbols = subprocess.run(["arm-none-eabi-nm", "-u", str(obj)], text=True, capture_output=True,
                                     check=True).stdout
            for banned in ("malloc", "_Znw", "printf", "puts"):
                self.assertNotIn(banned, symbols)

class ToolBindingSourceTests(unittest.TestCase):
    def test_friend_lines_sit_on_existing_lines(self):
        modules = ROOT / "Firmware/src/modules"
        for path, line in (
                ("tools/extruder/Extruder.h", "float extruder_multiplier; friend class ToolBinding;"),
                ("tools/temperaturecontrol/TemperatureControl.h", "friend class HeaterBinding; friend class ToolBinding;"),
                ("utils/drillcycles/drillingcycles.h", "int   dwell_units; friend class ToolBinding;")):
            self.assertIn(line, (modules / path).read_text(), path)

    def test_no_manual_fire_or_raw_laser_route(self):
        text = (ROS / "ToolBinding.cpp").read_text() + (ROS / "ToolCore.cpp").read_text()
        for forbidden in ("handle_fire_cmd", "manual_fire", "set_laser_power", "pwm_pin", "ttl_pin"):
            self.assertFalse(forbidden in text, forbidden)

    def test_services_and_topic_are_wired(self):
        service = (ROS / "RosMotionService.cpp").read_text()
        for name in ("ros_service_ExtruderControl", "ros_service_ToolControl", "ros_service_RunCycle"):
            self.assertIn("set_service_handler(" + name, service)
        self.assertIn("ros_publisher_tools_state", (ROS / "RosTopicPublisher.cpp").read_text())


if __name__ == "__main__":
    unittest.main()
