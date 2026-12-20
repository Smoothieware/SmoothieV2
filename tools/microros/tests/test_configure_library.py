"""Render build metadata without modifying the immutable input snapshot."""
import importlib.util
import json
import os
from pathlib import Path
import tempfile
import unittest
import subprocess
import sys

MODULE = Path(__file__).resolve().parents[1] / "configure_library.py"


class LibraryConfigurationTests(unittest.TestCase):
    def setUp(self):
        self.assertTrue(MODULE.is_file(), "library metadata renderer is missing")
        spec = importlib.util.spec_from_file_location("configure_library", MODULE)
        self.renderer = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.renderer)
        temporary = tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"])
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name) / "source with spaces"
        self.clock = self.root / "microros/port/time_smoothie.c"
        self.clock.parent.mkdir(parents=True)
        self.clock.write_text("/* fixture clock provider */\n")
        self.metadata = self.root / "microros/colcon.meta"
        self.value = {"names": {"rcutils": {"cmake-args": [
            "-DRCUTILS_NO_FILESYSTEM=ON",
            "-DRCUTILS_SMOOTHIE_CLOCK_SOURCE=@SRC@/microros/port/time_smoothie.c"]}}}
        self.metadata.write_text(json.dumps(self.value))

    def test_renders_clock_path_with_spaces_and_preserves_input(self):
        before = self.metadata.read_bytes()
        rendered = self.renderer.render_metadata(self.root)
        self.assertEqual(rendered["names"]["rcutils"]["cmake-args"], [
            "-DRCUTILS_NO_FILESYSTEM=ON", "-DRCUTILS_SMOOTHIE_CLOCK_SOURCE=" + str(self.clock)])
        self.assertEqual(self.metadata.read_bytes(), before)

    def test_missing_clock_fails_instead_of_emitting_a_broken_build(self):
        self.clock.unlink()
        with self.assertRaisesRegex(ValueError, "clock source"):
            self.renderer.render_metadata(self.root)

    def test_missing_or_extra_placeholder_fails_closed(self):
        for replacement in ("/untracked/time.c", "@SRC@/wrong/time.c"):
            self.value["names"]["rcutils"]["cmake-args"][-1] = "-DRCUTILS_SMOOTHIE_CLOCK_SOURCE=" + replacement
            self.metadata.write_text(json.dumps(self.value))
            with self.assertRaisesRegex(ValueError, "clock source"):
                self.renderer.render_metadata(self.root)
        self.value["names"]["rcutils"]["cmake-args"] = [
            "-DRCUTILS_SMOOTHIE_CLOCK_SOURCE=@SRC@/microros/port/time_smoothie.c",
            "-DOTHER_PATH=@SRC@/unreviewed"]
        self.metadata.write_text(json.dumps(self.value))
        with self.assertRaisesRegex(ValueError, "placeholder"):
            self.renderer.render_metadata(self.root)

    def test_cmake_list_separator_in_source_path_is_rejected(self):
        renamed = self.root.with_name("source;split")
        self.root.rename(renamed)
        with self.assertRaisesRegex(ValueError, "CMake"):
            self.renderer.render_metadata(renamed)

    def test_typed_duplicate_clock_override_is_rejected(self):
        self.value["names"]["rcutils"]["cmake-args"].append(
            "-DRCUTILS_SMOOTHIE_CLOCK_SOURCE:FILEPATH=/untracked/time.c")
        self.metadata.write_text(json.dumps(self.value))
        with self.assertRaisesRegex(ValueError, "duplicated"):
            self.renderer.render_metadata(self.root)

    def test_cli_creates_generated_metadata_outside_snapshot(self):
        output = self.root.parent / "generated metadata.json"
        result = subprocess.run([sys.executable, str(MODULE), "--source-root", str(self.root),
                                 "--output", str(output)], text=True, capture_output=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertEqual(json.loads(result.stdout)["type"], "artifact")
        generated = json.loads(output.read_text())
        self.assertEqual(generated["names"]["rcutils"]["cmake-args"][-1],
                         "-DRCUTILS_SMOOTHIE_CLOCK_SOURCE=" + str(self.clock))

    def test_cli_preserves_existing_output_and_snapshot_files(self):
        outside = self.root.parent / "existing metadata.json"
        outside.write_text("owned by another build")
        for output in (outside, self.metadata, self.root / "generated.json"):
            result = subprocess.run([sys.executable, str(MODULE), "--source-root", str(self.root),
                                     "--output", str(output)], text=True, capture_output=True)
            self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
            self.assertEqual(json.loads(result.stdout)["type"], "error")
        self.assertEqual(outside.read_text(), "owned by another build")
        self.assertEqual(json.loads(self.metadata.read_text()), self.value)
        self.assertFalse((self.root / "generated.json").exists())
