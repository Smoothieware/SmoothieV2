"""T14 bounded compatibility G-code and legacy parity."""
import os
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
SRC = ROOT / "Firmware/src"
ROS = SRC / "modules/utils/microros"
NATIVE = Path(__file__).parent / "native"


def build_and_run(test, name, sources, includes):
    with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
        executable = Path(directory) / name
        flags = [f for include in includes for f in ("-I", str(include))]
        build = subprocess.run(["c++", "-std=c++14", "-Wall", "-Wextra", "-Werror", *flags,
                                *map(str, sources), "-o", str(executable)],
                               text=True, capture_output=True, check=False)
        test.assertEqual(build.returncode, 0, build.stdout + build.stderr)
        result = subprocess.run([str(executable)], text=True, capture_output=True, check=False)
        print(result.stdout.strip())
        test.assertEqual(result.returncode, 0, result.stdout + result.stderr)


class GcodeCoreTests(unittest.TestCase):
    def test_cases(self):
        build_and_run(self, "gcode-core", [NATIVE / "gcode_core_test.cpp", ROS / "GcodeCore.cpp"], [ROS])

    def test_core_compiles_for_cortex_m7_without_heap(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            obj = Path(directory) / "g.o"
            built = subprocess.run(["arm-none-eabi-g++", "-std=gnu++14", "-mcpu=cortex-m7", "-mthumb",
                                    "-mfpu=fpv5-d16", "-mfloat-abi=hard", "-fno-exceptions", "-fno-rtti",
                                    "-Wall", "-Wextra", "-Werror", "-O2", "-I", str(ROS), "-c",
                                    str(ROS / "GcodeCore.cpp"), "-o", str(obj)],
                                   text=True, capture_output=True, check=False)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
            symbols = subprocess.run(["arm-none-eabi-nm", "-u", str(obj)], text=True, capture_output=True,
                                     check=True).stdout
        for banned in ("malloc", "_Znw", "printf", "puts", "send_message_queue"):
            self.assertFalse(banned in symbols, banned)


class GcodeWiringTests(unittest.TestCase):
    def test_service_is_registered_and_gated(self):
        service = (ROS / "RosMotionService.cpp").read_text()
        self.assertIn("set_service_handler(ros_service_SendGcode", service)
        self.assertIn("GcodeCore::well_formed", service)       # bounded ingress
        self.assertIn("set_text(s.output_tail, out.tail);", service)  # 256-byte owned tail
        module = (ROS / "MicroRosModule.cpp").read_text()
        self.assertIn("case Kind::Gcode: return RosArea::Gcode;", module)  # allow_gcode, off by default
        self.assertIn("allow_gcode{false}", (ROS / "RosConfiguration.h").read_text())

    def test_output_slot_is_owned_not_borrowed(self):
        binding = (ROS / "GcodeBinding.cpp").read_text()
        self.assertIn("static OutputStream", binding)          # lives for the whole run
        self.assertIn("THEDISPATCHER->dispatch(", binding)     # command thread, no queue
        for forbidden in ("send_message_queue", "new OutputStream", "delete "):
            self.assertFalse(forbidden in binding, forbidden)

    def test_no_typed_endpoint_parses_console_prose(self):
        for path in sorted(ROS.glob("*.cpp")):
            text = path.read_text()
            for pattern in (r"strstr\(", r"\.find\(\"ok", r"\"error:\"\s*\)", r"compare\(\"ok"):
                self.assertIsNone(re.search(pattern, text), f"{path.name}: {pattern}")


class LegacyIngressTests(unittest.TestCase):
    def test_workflows_replay_under_lease(self):
        build_and_run(self, "legacy-replay", [NATIVE / "legacy_replay_test.cpp"], [ROS])

    def test_every_queue_source_is_bounded(self):
        # MessageQueue copies with strcpy into MAX_LINE_LENGTH (132) bytes;
        # each sender must bound its own line.
        self.assertIn("#define MAX_LINE_LENGTH 132", (SRC / "libs/MessageQueue.h").read_text())
        consoles = (SRC / "Consoles.cpp").read_text()
        self.assertIn("} else if(cnt >= MAX_LINE_LENGTH - 1) {", consoles)
        self.assertIn("char line[132];", (SRC / "modules/utils/network/Shell.cpp").read_text())
        self.assertIn("char buf[130];", (SRC / "modules/utils/player/Player.cpp").read_text())
        # Line-edit mode reads up to 255 bytes and button-box actions come from
        # config.ini: both checked when micro-ROS is built in.
        self.assertIn("if(microros_hooks::enabled && n > MAX_LINE_LENGTH)", (SRC / "CommandShell.cpp").read_text())
        buttons = (SRC / "modules/utils/buttonbox/buttonbox.cpp").read_text()
        self.assertEqual(buttons.count("microros_hooks::enabled && strlen(cmd) >= MAX_LINE_LENGTH"), 2)

    def test_network_shell_keeps_stream_until_done(self):
        shell = (SRC / "modules/utils/network/Shell.cpp").read_text()
        self.assertIn("if(p_shell->os->is_done()) {", shell)
        self.assertIn("gc.push_back(p_shell->os);", shell)


if __name__ == "__main__":
    unittest.main()
