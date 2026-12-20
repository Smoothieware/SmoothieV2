"""Colliding registrations must not remove another module's registry entry."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
NATIVE = Path(__file__).resolve().parent / "native"


class ModuleRegistryTests(unittest.TestCase):
    def test_collisions_preserve_the_original_module(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            executable = Path(directory) / "registry-test"
            command = ["c++", "-std=c++14", "-I", str(NATIVE / "module_fake"),
                       "-I", str(ROOT / "Firmware/src"),
                       str(ROOT / "Firmware/src/Module.cpp"),
                       str(NATIVE / "module_registry_test.cpp"), "-o", str(executable)]
            built = subprocess.run(command, text=True, capture_output=True, check=False)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
            for case in ("normal-lifecycle", "duplicate-instance", "duplicate-singleton",
                         "singleton-over-group", "instance-over-singleton"):
                with self.subTest(case=case):
                    result = subprocess.run([str(executable), case], text=True,
                                            capture_output=True, check=False)
                    self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
