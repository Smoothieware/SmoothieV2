"""Static service storage must fail closed on unbounded input and overwrites."""
import os
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
TOOL = ROOT / "tools/microros/render_service_storage.py"
PACKAGE = ROOT / "ros2/smoothie_interfaces"


class ServiceStorageTests(unittest.TestCase):
    def test_render_refuses_overwrite(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            output = Path(directory) / "storage.inc"
            command = [sys.executable, str(TOOL), "--package", str(PACKAGE), "--output", str(output)]
            result = subprocess.run(command, capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            original = output.read_bytes()
            result = subprocess.run(command, capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertEqual(output.read_bytes(), original)

    def test_unbounded_service_produces_no_partial_artifact(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            package = Path(directory) / "package"
            (package / "srv").mkdir(parents=True)
            # The complete service set is required; copy only small source inputs.
            for source in PACKAGE.glob("srv/*.srv"):
                (package / "srv" / source.name).write_bytes(source.read_bytes())
            (package / "msg").mkdir()
            for source in PACKAGE.glob("msg/*.msg"):
                (package / "msg" / source.name).write_bytes(source.read_bytes())
            (package / "srv/GetInfo.srv").write_text("string unlimited\n---\nResult result\n")
            output = Path(directory) / "storage.inc"
            result = subprocess.run([sys.executable, str(TOOL), "--package", str(package),
                                     "--output", str(output)], capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertFalse(output.exists())
            report = json.loads(result.stdout)
            self.assertEqual(report["type"], "error")
            self.assertIn("unbounded string", report["message"])


class PublisherStorageTests(unittest.TestCase):
    """T09 topic path: every publisher type gets bounded storage too."""

    def render(self):
        directory = tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"])
        self.addCleanup(directory.cleanup)
        output = Path(directory.name) / "storage.inc"
        result = subprocess.run([sys.executable, str(TOOL), "--package", str(PACKAGE), "--output", str(output)],
                                capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        return output.read_text()

    def test_every_publisher_type_has_storage(self):
        sys.path.insert(0, str(TOOL.parent))
        from endpoint_manifest import PUBLISHER_TYPES
        text = self.render()
        for name, kind in PUBLISHER_TYPES.items():
            key = kind.replace("/", "__")
            self.assertIn(f"struct Storage_{key} {{", text, name)

    def test_standard_bounds_follow_codec_profile(self):
        profile = json.loads((TOOL.parent / "integration/standard_fixture_profile.json").read_text())
        text = self.render()
        for field, caps in profile["field_caps"].items():
            package, _, rest = field.split("/", 2)
            message, member = rest.split(".")
            backing = text.split(f"struct Backing_{package}__msg__{message} {{", 1)[1].split("\n};", 1)[0]
            if caps.get("sequence"):
                self.assertIn(f"{member}_data[{caps['sequence']}]", backing, field)
            if "string" in caps:
                self.assertIn(f"{member}_text", backing, field)
                self.assertIn(f"[{caps['string'] + 1}];", backing, field)


    def test_diagnostics_bounds_fit_what_is_published(self):
        # RAM: DiagnosticArray sized the shared reply buffer. The publisher
        # fills four entries of at most four values with short texts.
        caps = json.loads((TOOL.parent / "integration/standard_fixture_profile.json").read_text())["field_caps"]
        d = "diagnostic_msgs/msg/"
        self.assertEqual(caps[d + "DiagnosticArray.status"], {"sequence": 4})
        self.assertEqual(caps[d + "DiagnosticStatus.values"], {"sequence": 4})
        self.assertEqual(caps[d + "DiagnosticStatus.message"], {"string": 32})
        self.assertEqual(caps[d + "DiagnosticStatus.hardware_id"], {"string": 16})
        self.assertEqual(caps[d + "KeyValue.key"], {"string": 24})
        self.assertEqual(caps[d + "KeyValue.value"], {"string": 24})
        source = (TOOL.parents[2] / "Firmware/src/modules/utils/microros/RosTopicPublisher.cpp").read_text()
        body = source.split("void RosTopicPublisher::diagnostics(", 1)[1].split("\n}\n", 1)[0]
        self.assertEqual(body.count("= entry("), 4)
        for name in ("config", "safety", "memory", "lost"):
            self.assertLessEqual(body.count(f"value({name},"), 4, name)


class PublisherTableTests(unittest.TestCase):
    """Publisher indexes, rates and pages generated beside the service replies."""

    def test_table(self):
        sys.path.insert(0, str(TOOL.parent))
        from endpoint_manifest import PUBLISHER_TYPES, TOPIC_PROFILES
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            output = Path(directory) / "replies.inc"
            result = subprocess.run([sys.executable, str(TOOL.parent / "render_service_replies.py"),
                                     "--package", str(PACKAGE), "--output", str(output)],
                                    capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            text = output.read_text()
        for index, name in enumerate(PUBLISHER_TYPES):
            self.assertIn(f"    ros_publisher_{name.replace('/', '_')} = {index},", text)
        rates = [TOPIC_PROFILES[name][2] or 0 for name in PUBLISHER_TYPES]
        self.assertIn("ros_publisher_rate_hz[] = {" + ", ".join(map(str, rates)) + "};", text)
        # Paged arrays: the page fits the 1,000-byte best-effort budget at
        # the measured worst-case entry size (eight-entry minus one-entry, /7).
        manifest = {e["name"]: e for e in json.loads((ROOT / "microros/endpoint-manifest.json").read_text())["endpoints"]}
        line = next(l for l in text.splitlines() if l.startswith("static constexpr uint8_t ros_publisher_page_entries"))
        pages = [int(v) for v in line.split("{")[1].rstrip("};").split(",")]
        expected = {"motors/state": 4, "temperatures/state": 5, "inputs/state": 7, "tools/state": 1,
                    "outputs/state": 8, "voltage/state": 8, "state": 0}
        for index, name in enumerate(PUBLISHER_TYPES):
            if name in expected:
                self.assertEqual(pages[index], expected[name], name)
            paging = manifest[name].get("paging")
            if paging:
                one, full = paging["max_single_entry_page_bytes"], manifest[name]["max_serialized_bytes"]
                per = -(-(full - one) // 7)
                self.assertLessEqual(one + (pages[index] - 1) * per, 1000, name)
        self.assertIn("constexpr size_t publisher_buffer_bytes", text)
