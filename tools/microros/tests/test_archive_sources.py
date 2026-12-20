"""Archive identity checks must detect changed bytes, modes and unsafe entries."""
import hashlib
import importlib.util
import io
import os
from pathlib import Path
import tarfile
import tempfile
import unittest

MODULE = Path(__file__).resolve().parents[1] / "check_archive_sources.py"


class ArchiveSourceTests(unittest.TestCase):
    def setUp(self):
        self.assertTrue(MODULE.is_file(), "archive source verifier is missing")
        spec = importlib.util.spec_from_file_location("check_archive_sources", MODULE)
        self.verifier = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.verifier)
        temporary = tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"])
        self.addCleanup(temporary.cleanup)
        self.archive = Path(temporary.name) / "sources.tar"

    def write_archive(self, entries):
        with tarfile.open(self.archive, "w") as archive:
            for name, data, mode, kind in entries:
                member = tarfile.TarInfo(name)
                member.mode = mode
                member.type = kind
                if kind == tarfile.SYMTYPE:
                    member.linkname = data.decode()
                    archive.addfile(member)
                else:
                    member.size = len(data)
                    archive.addfile(member, io.BytesIO(data))
        return hashlib.sha256(self.archive.read_bytes()).hexdigest()

    def check(self, sha):
        return self.verifier.verify_archive(self.archive, sha, [
            {"name": "fixture", "path": "src/pkg", "tree":
             "aaa96ced2d9a1c8e72c56b253a0e2fe78393feb7"}])

    def test_original_archive_matches_git_tree_without_extraction(self):
        sha = self.write_archive([("src/pkg/hello.txt", b"hello\n", 0o644, tarfile.REGTYPE)])
        self.assertEqual(self.check(sha), [{"name": "fixture", "path": "src/pkg", "tree":
                         "aaa96ced2d9a1c8e72c56b253a0e2fe78393feb7"}])
        self.assertEqual(list(self.archive.parent.iterdir()), [self.archive])

    def test_changed_bytes_executable_mode_or_symlink_change_tree(self):
        for data, mode, kind in ((b"changed\n", 0o644, tarfile.REGTYPE),
                                 (b"hello\n", 0o755, tarfile.REGTYPE),
                                 (b"hello\n", 0o777, tarfile.SYMTYPE)):
            sha = self.write_archive([("src/pkg/hello.txt", data, mode, kind)])
            with self.assertRaisesRegex(ValueError, "tree mismatch"):
                self.check(sha)

    def test_archive_hash_mismatch_is_rejected(self):
        self.write_archive([("src/pkg/hello.txt", b"hello\n", 0o644, tarfile.REGTYPE)])
        with self.assertRaisesRegex(ValueError, "archive hash"):
            self.check("0" * 64)

    def test_empty_dependency_inventory_cannot_report_success(self):
        sha = self.write_archive([("src/pkg/hello.txt", b"hello\n", 0o644, tarfile.REGTYPE)])
        with self.assertRaisesRegex(ValueError, "empty dependency"):
            self.verifier.verify_archive(self.archive, sha, [])

    def test_missing_dependency_and_duplicate_members_are_rejected(self):
        entry = ("src/other/hello.txt", b"hello\n", 0o644, tarfile.REGTYPE)
        sha = self.write_archive([entry])
        with self.assertRaisesRegex(ValueError, "missing dependency"):
            self.check(sha)
        entry = ("src/pkg/hello.txt", b"hello\n", 0o644, tarfile.REGTYPE)
        sha = self.write_archive([entry, entry])
        with self.assertRaisesRegex(ValueError, "duplicate"):
            self.check(sha)

    def test_traversal_absolute_and_hardlink_entries_are_rejected(self):
        for name, kind in (("src/../escape", tarfile.REGTYPE),
                           ("/absolute", tarfile.REGTYPE),
                           ("src/pkg/link", tarfile.LNKTYPE)):
            sha = self.write_archive([(name, b"", 0o644, kind)])
            with self.assertRaises(ValueError):
                self.check(sha)

    def test_workspace_selection_keeps_every_member_of_named_workspaces(self):
        dependencies = [{"name": "mcu_ws/a"}, {"name": "mcu_ws/b"}, {"name": "dev_ws/c"},
                        {"name": "host/d"}, {"name": "mcu_wsx/e"}]
        selected = self.verifier.select_workspaces(dependencies, ["mcu_ws", "dev_ws"])
        self.assertEqual([d["name"] for d in selected], ["mcu_ws/a", "mcu_ws/b", "dev_ws/c"])
        self.assertEqual(self.verifier.select_workspaces(dependencies, None), dependencies)
        with self.assertRaisesRegex(ValueError, "no locked dependency"):
            self.verifier.select_workspaces(dependencies, ["other_ws"])
