"""Entity-table generation must not overwrite build inputs or user data."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

TOOLS = Path(__file__).resolve().parents[1]


class EntityTableTests(unittest.TestCase):
    def test_existing_output_is_preserved(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            output = Path(directory) / "table.inc"
            original = b"owned data\x00\xff"
            output.write_bytes(original)
            run = subprocess.run([sys.executable, str(TOOLS / "render_entity_table.py"),
                                  "--output", str(output)], capture_output=True, text=True)
            self.assertNotEqual(run.returncode, 0)
            self.assertEqual(output.read_bytes(), original)

    def test_missing_output_directory_is_not_created(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            parent = Path(directory) / "missing"
            run = subprocess.run([sys.executable, str(TOOLS / "render_entity_table.py"),
                                  "--output", str(parent / "table.inc")], capture_output=True, text=True)
            self.assertNotEqual(run.returncode, 0)
            self.assertFalse(parent.exists())

    def test_handles_bypass_dispatcher_and_introspection(self):
        # RAM: the rosidl_typesupport_c dispatcher pulls the introspection
        # tables (about 40 KB of .data) into the image; ask the micro-ROS
        # typesupport for its handles directly.
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            output = Path(directory) / "table.inc"
            run = subprocess.run([sys.executable, str(TOOLS / "render_entity_table.py"),
                                  "--output", str(output)], capture_output=True, text=True)
            self.assertEqual(run.returncode, 0, run.stdout + run.stderr)
            text = output.read_text()
        self.assertNotIn("(rosidl_typesupport_c,", text)
        self.assertIn("__rosidl_typesupport_microxrcedds_c.h>", text)
        self.assertEqual(text.count("MESSAGE_SYMBOL_NAME(rosidl_typesupport_microxrcedds_c,"), 13)
        # Service handles are not declared by the generated headers.
        self.assertEqual(text.count("const rosidl_service_type_support_t *ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME("
                                    "rosidl_typesupport_microxrcedds_c, smoothie_interfaces, srv,"), 26)
        self.assertIn('extern "C" {', text)
