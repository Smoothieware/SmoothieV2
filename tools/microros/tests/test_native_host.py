"""Observed native inputs must detect file, resolver and package drift."""
import hashlib
import importlib.util
import os
from pathlib import Path
import tempfile
import unittest

MODULE = Path(__file__).resolve().parents[1] / "check_native_host.py"


class NativeHostTests(unittest.TestCase):
    def setUp(self):
        self.assertTrue(MODULE.is_file(), "native host input verifier is missing")
        spec = importlib.util.spec_from_file_location("check_native_host", MODULE)
        self.verifier = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.verifier)
        temporary = tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"])
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.binary = self.root / "compiler-1"
        self.binary.write_bytes(b"fixture compiler bytes")
        self.launcher = self.root / "compiler"
        self.launcher.symlink_to(self.binary.name)
        sha = hashlib.sha256(b"fixture compiler bytes").hexdigest()
        self.lock = {"schema": 1, "qualification": "candidate", "unverified": ["headers"],
                     "tools": [{"tool": "compiler", "path": str(self.launcher),
                                "resolved": str(self.binary), "sha256": sha}],
                     "files": [{"path": str(self.binary), "sha256": sha}],
                     "packages": [{"name": "example-compiler", "version": "1.0", "architecture": "amd64"}]}
        self.packages = {"example-compiler": ("1.0", "amd64")}

    def check(self):
        return self.verifier.check_native_host(self.lock, self.packages)

    def test_matching_observed_inputs_do_not_promote_qualification(self):
        self.assertEqual(self.check(), [])
        self.assertEqual(self.lock["qualification"], "candidate")
        self.assertEqual(self.lock["unverified"], ["headers"])

    def test_changed_or_missing_binary_is_rejected(self):
        self.binary.write_bytes(b"changed compiler")
        self.assertTrue(any("hash mismatch" in e for e in self.check()))
        self.binary.unlink()
        self.assertTrue(any("cannot read" in e for e in self.check()))

    def test_redirected_launcher_with_identical_bytes_is_rejected(self):
        replacement = self.root / "compiler-2"
        replacement.write_bytes(self.binary.read_bytes())
        self.launcher.unlink()
        self.launcher.symlink_to(replacement.name)
        self.assertTrue(any("resolved path" in e for e in self.check()))

    def test_missing_version_changed_version_and_architecture_are_rejected(self):
        for packages in ({}, {"example-compiler": ("2.0", "amd64")},
                         {"example-compiler": ("1.0", "arm64")}):
            self.packages = packages
            self.assertTrue(any("package mismatch" in e for e in self.check()))

    def test_empty_manifest_sections_are_rejected(self):
        for section in ("tools", "files", "packages"):
            original = self.lock[section]
            self.lock[section] = []
            self.assertTrue(any(section in e for e in self.check()))
            self.lock[section] = original

    def test_malformed_entry_and_symlink_loop_report_errors(self):
        self.lock["files"][0]["sha256"] = "not-a-hash"
        self.assertTrue(any("invalid" in e for e in self.check()))
        self.lock["files"] = [{"path": str(self.binary), "sha256": "0" * 64}]
        self.launcher.unlink()
        self.launcher.symlink_to(self.launcher.name)
        self.assertTrue(any("cannot resolve" in e for e in self.check()))
