"""T16 endpoint completeness: every declared service answered, every declared topic published."""
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
ROS = ROOT / "Firmware/src/modules/utils/microros"
NATIVE = Path(__file__).parent / "native"
sys.path.insert(0, str(ROOT / "tools/microros"))
import endpoint_manifest  # noqa: E402

sys.path.insert(0, str(Path(__file__).parent))
from test_gcode_compat import build_and_run  # noqa: E402


def sources():
    return "".join(p.read_text() for p in sorted(ROS.glob("*.cpp")))


class StateCoreTests(unittest.TestCase):
    def test_cases(self):
        build_and_run(self, "state-core", [NATIVE / "state_core_test.cpp", ROS / "StateCore.cpp"], [ROS])

    def test_core_compiles_for_cortex_m7_without_heap(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            obj = Path(directory) / "s.o"
            built = subprocess.run(["arm-none-eabi-g++", "-std=gnu++14", "-mcpu=cortex-m7", "-mthumb",
                                    "-mfpu=fpv5-d16", "-mfloat-abi=hard", "-fno-exceptions", "-fno-rtti",
                                    "-Wall", "-Wextra", "-Werror", "-O2", "-I", str(ROS), "-c",
                                    str(ROS / "StateCore.cpp"), "-o", str(obj)],
                                   text=True, capture_output=True, check=False)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
            symbols = subprocess.run(["arm-none-eabi-nm", "-u", str(obj)], text=True, capture_output=True,
                                     check=True).stdout
        for banned in ("malloc", "_Znw", "printf", "puts"):
            self.assertFalse(banned in symbols, banned)


class EndpointCompletenessTests(unittest.TestCase):
    def test_every_service_type_has_a_handler(self):
        text = sources()
        missing = sorted(t for t in set(endpoint_manifest.SERVICE_TYPES.values())
                         if f"set_service_handler(ros_service_{t}," not in text)
        self.assertEqual(missing, [])

    def test_every_publisher_is_published(self):
        topics = (ROS / "RosTopicPublisher.cpp").read_text()
        missing = sorted(name for name in endpoint_manifest.PUBLISHER_TYPES
                         if not re.search(r"(publish\(|topic = )ros_publisher_" + name.replace("/", "_") + r"\b", topics))
        self.assertEqual(missing, [])

    def test_lifecycle_deactivation_is_enforced_at_apply(self):
        module = (ROS / "MicroRosModule.cpp").read_text()
        self.assertIn("case Kind::Lifecycle:", module)
        self.assertIn("ros_deactivated()", module)          # actuator requests refused while deactivated

    def test_no_stale_not_ready_note(self):
        self.assertNotIn("Services without a handler still answer NOT_READY", (ROS / "MicroRosModule.cpp").read_text())
        topics_doc = (ROOT / "documentation/micro-ros/topics.md").read_text()
        self.assertNotIn("Not published yet", topics_doc)



class ScratchTests(unittest.TestCase):
    """RAM: per-call work buffers of ROS-task code share one scratch area."""

    def test_no_per_call_page_or_row_statics(self):
        for path in (ROS / "RosTopicPublisher.cpp", ROS / "RosMotionService.cpp"):
            text = path.read_text()
            self.assertNotRegex(text, r"static ResourceRegistry::Page", path.name)
            self.assertNotRegex(text, r"static Row rows\[", path.name)
            self.assertNotRegex(text, r"static (JobCore::Snapshot|MotionCore::Op|char paths)", path.name)
            self.assertIn("RosScratch::take<", text, path.name)

    def test_startup_and_command_thread_buffers_are_shared(self):
        module = (ROS / "MicroRosModule.cpp").read_text()
        self.assertIn("RosScratch::take<InstanceCollector>()", module)
        self.assertNotRegex(module, r"static TopicCore::(Motor|Temperature|Input|Output|Tool|Voltage)Snapshot ")
        self.assertEqual(module.count("static unsigned char sample_storage"), 1)
        self.assertLess(module.index("static unsigned char sample_storage"), module.index("T &command_sample()"))
        publisher = (ROS / "RosTopicPublisher.h").read_text()
        self.assertNotRegex(publisher, r"TopicCore::\w+Snapshot \w+_\{")

    def test_binding_tables_are_sized_to_the_configured_counts(self):
        for name in ("OutputBinding.h", "HeaterBinding.h", "InputBinding.h"):
            text = (ROS / name).read_text()
            self.assertNotRegex(text, r"\[(OutputCore::max_outputs|HeaterCore::max_heaters|max_extras|max_endstops)\]\[33\]", name)
            self.assertIn("std::unique_ptr<", text, name)

    def test_scratch_is_one_buffer(self):
        text = (ROS / "RosScratch.h").read_text()
        self.assertEqual(text.count("static unsigned char"), 1)
        self.assertIn('static_assert(sizeof(T) <= bytes', text)


if __name__ == "__main__":
    unittest.main()
