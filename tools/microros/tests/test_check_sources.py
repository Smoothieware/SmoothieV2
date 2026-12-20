"""Behavioral checks for the offline source-lock validator."""

import hashlib
import importlib.util
import json
import os
import inspect
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
from unittest.mock import patch


MODULE = Path(__file__).resolve().parents[1] / "check_sources.py"
SPEC = importlib.util.spec_from_file_location("check_sources", MODULE)
validator = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(validator)


class SourceLockTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"])
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        (self.root / "Firmware/src/modules/tools/example").mkdir(parents=True)
        (self.root / "flashloader").mkdir()
        (self.root / "tools").mkdir()
        (self.root / "documentation/micro-ros").mkdir(parents=True)
        (self.root / "documentation/micro-ros/source-inventory.csv").write_text(
            "source_path,family,status,evidence_or_reason\n"
            "Firmware/src/modules/tools,group,UNIMPLEMENTED,pending\n"
            "Firmware/src/modules/tools/example,example,UNIMPLEMENTED,pending\n", encoding="utf-8")
        (self.root / "tools/dfu.py").write_bytes(b"")
        (self.root / "LICENSE").write_text("license\n", encoding="utf-8")
        self.lock = {
            "schema": 1,
            "firmware": {"commit": "a" * 40, "tree": "b" * 40, "license_file": "LICENSE",
                         "license_sha256": "c0c56958ef8be5c1979366896b7e0c7206949a5aa2b23f51429c7f56b10990d3",
                         "source_file_sha256": {"tools/dfu.py": "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"},
                         "source_tree_sha256": {name: validator.digest_tree(self.root / name)
                                                for name in ("Firmware", "flashloader")}},
            "dependencies": [],
            "source_families": ["Firmware/src/modules/tools", "Firmware/src/modules/tools/example"],
        }

    def check(self):
        lock_path = self.root / "sources.lock.yaml"
        lock_path.write_text(json.dumps(self.lock), encoding="utf-8")
        return validator.check_sources(lock_path, self.root)

    def test_lock_rejects_moving_refs(self):
        self.lock["firmware"]["commit"] = "master"
        self.assertTrue(any("commit" in item and "immutable" in item for item in self.check().errors))

    def test_lock_requires_firmware_repository(self):
        self.assertTrue(any("firmware.repository" in item for item in self.check().errors))

    def test_lock_rejects_missing_or_moving_board_identities(self):
        self.assertTrue(any("board_sources" in item for item in self.check().errors))
        self.lock["board_sources"] = {"repository": "https://example.org/board.git",
                                      "commit": "main", "prime2660_tree": "a" * 40,
                                      "prime2590_tree": "b" * 40}
        self.assertTrue(any("board_sources.commit" in item for item in self.check().errors))
        self.lock["board_sources"]["commit"] = "c" * 40
        del self.lock["board_sources"]["prime2590_tree"]
        self.assertTrue(any("board_sources.prime2590_tree" in item for item in self.check().errors))

    def test_locked_sources_require_board_checkout_verification(self):
        self.lock["qualification"] = "locked"
        self.lock["board_sources"] = {"repository": "https://example.org/board.git",
                                      "commit": "c" * 40, "prime2660_tree": "d" * 40,
                                      "prime2590_tree": "e" * 40}
        self.assertTrue(any("board_sources" in item and "checkout" in item
                            for item in self.check().errors))

    def test_board_checkout_rejects_wrong_identity_and_dirty_tree(self):
        self.lock["board_sources"] = {"repository": "https://example.org/board.git",
                                      "commit": "c" * 40, "prime2660_tree": "d" * 40,
                                      "prime2590_tree": "e" * 40}
        board = self.root / "board"
        board.mkdir()
        lock_path = self.root / "sources.lock.yaml"
        lock_path.write_text(json.dumps(self.lock), encoding="utf-8")
        identities = {"HEAD^{commit}": "c" * 40, "HEAD:V2_P11_Prime2660": "d" * 40,
                      "HEAD:V2_P12_Prime2590": "e" * 40}
        def fake_git(root, expression):
            return identities.get(expression) if root == board else None
        with patch.object(validator, "_git_value", side_effect=fake_git), \
             patch.object(validator.subprocess, "run", return_value=subprocess.CompletedProcess([], 0, "", "")) as status:
            clean = validator.check_sources(lock_path, self.root, board_root=board)
            self.assertFalse(any("board_sources" in item for item in clean.errors))
            identities["HEAD:V2_P12_Prime2590"] = "f" * 40
            wrong = validator.check_sources(lock_path, self.root, board_root=board)
            self.assertTrue(any("board_sources.prime2590_tree" in item for item in wrong.errors))
            status.return_value = subprocess.CompletedProcess([], 0, " M V2_P11_Prime2660/board.kicad_sch\n", "")
            dirty = validator.check_sources(lock_path, self.root, board_root=board)
            self.assertTrue(any("board_sources" in item and "changes" in item for item in dirty.errors))

    def test_lock_requires_dependency_repository(self):
        self.lock["dependencies"] = [{"name": "client", "path": "missing", "patches": []}]
        self.assertTrue(any("client.repository" in item for item in self.check().errors))

    def test_lock_requires_tree_and_license(self):
        del self.lock["firmware"]["tree"]
        self.lock["firmware"]["license_file"] = "missing-license"
        errors = self.check().errors
        self.assertTrue(any("tree" in item for item in errors))
        self.assertTrue(any("license" in item for item in errors))

    def test_firmware_license_change_is_rejected(self):
        (self.root / "LICENSE").write_text("changed\n", encoding="utf-8")
        self.assertTrue(any("firmware.license_sha256" in item for item in self.check().errors))

    def test_modified_dfu_packager_is_rejected(self):
        (self.root / "tools/dfu.py").write_text("changed", encoding="utf-8")
        self.assertTrue(any("firmware.tools/dfu.py" in item for item in self.check().errors))

    def test_inventory_rejects_unclassified_source_family(self):
        (self.root / "Firmware/src/modules/tools/new_family").mkdir()
        self.assertTrue(any("new_family" in item for item in self.check().errors))

    def test_inventory_rejects_unclassified_top_level_directory(self):
        (self.root / "Firmware/src/modules/new_group").mkdir()
        self.assertTrue(any("new_group" in item for item in self.check().errors))

    def test_inventory_rejects_locked_family_missing_from_source(self):
        self.lock["source_families"].append("Firmware/src/modules/tools/missing")
        inventory = self.root / "documentation/micro-ros/source-inventory.csv"
        with inventory.open("a", encoding="utf-8") as stream:
            stream.write("Firmware/src/modules/tools/missing,missing,UNIMPLEMENTED,pending\n")
        self.assertTrue(any("missing" in error and "source_families" in error
                            for error in self.check().errors))

    def test_inventory_requires_classification_for_every_locked_family(self):
        inventory = self.root / "documentation/micro-ros/source-inventory.csv"
        inventory.write_text("source_path,family,status,evidence_or_reason\n"
                             "Firmware/src/modules/tools,group,UNIMPLEMENTED,pending\n", encoding="utf-8")
        self.assertTrue(any("source-inventory" in error and "tools/example" in error
                            for error in self.check().errors))

    def test_inventory_rejects_duplicate_source_rows(self):
        inventory = self.root / "documentation/micro-ros/source-inventory.csv"
        with inventory.open("a", encoding="utf-8") as stream:
            stream.write("Firmware/src/modules/tools,group,UNIMPLEMENTED,pending\n")
        self.assertTrue(any("source-inventory" in error and "duplicate" in error
                            for error in self.check().errors))

    def test_inventory_requires_status_and_evidence(self):
        inventory = self.root / "documentation/micro-ros/source-inventory.csv"
        inventory.write_text("source_path,family,status,evidence_or_reason\n"
                             "Firmware/src/modules/tools,group,,\n"
                             "Firmware/src/modules/tools/example,example,UNIMPLEMENTED,pending\n", encoding="utf-8")
        self.assertTrue(any("source-inventory" in error and "tools" in error
                            for error in self.check().errors))

    def test_lock_rejects_empty_dependency_inventory(self):
        self.assertTrue(any("dependencies" in item for item in self.check().errors))

    def test_lock_rejects_duplicate_dependency_names(self):
        dependency = {"name": "client", "commit": "c" * 40,
                      "tree": "d" * 40, "path": "missing", "license_file": "LICENSE"}
        self.lock["dependencies"] = [dependency, dict(dependency)]
        self.assertTrue(any("duplicate" in item and "client" in item for item in self.check().errors))

    def test_lock_rejects_dependency_without_checkout(self):
        self.lock["dependencies"] = [{"name": "client", "commit": "c" * 40,
                                      "tree": "d" * 40, "path": "missing",
                                      "license_file": "LICENSE"}]
        self.assertTrue(any("client.path" in item for item in self.check().errors))

    def test_firmware_checkout_identity_is_required(self):
        self.assertTrue(any("firmware" in item and "checkout" in item for item in self.check().errors))

    def test_firmware_source_digest_detects_unrecorded_changes(self):
        (self.root / "Firmware/src/modules/tools/example/new.cpp").write_text("changed", encoding="utf-8")
        self.assertTrue(any("firmware.Firmware" in item and "differ" in item for item in self.check().errors))

    def test_fork_digest_requires_verified_baseline_and_matches_working_tree(self):
        self.assertIn("baseline_root", inspect.signature(validator.check_sources).parameters)
        baseline = self.root / "baseline"
        baseline.mkdir()
        shutil.copytree(self.root / "Firmware", baseline / "Firmware")
        (self.root / "Firmware/src/modules/tools/example/new.cpp").write_text("fork", encoding="utf-8")
        self.lock["firmware"]["fork_source_tree_sha256"] = {
            "Firmware": validator.digest_tree(self.root / "Firmware")}
        lock_path = self.root / "sources.lock.yaml"
        lock_path.write_text(json.dumps(self.lock), encoding="utf-8")
        good = validator.check_sources(lock_path, self.root, baseline_root=baseline)
        self.assertFalse(any("firmware.Firmware" in item for item in good.errors))
        missing = validator.check_sources(lock_path, self.root)
        self.assertTrue(any("firmware.Firmware" in item and "baseline" in item for item in missing.errors))
        (baseline / "Firmware/src/modules/tools/example/base.cpp").write_text("changed", encoding="utf-8")
        wrong_base = validator.check_sources(lock_path, self.root, baseline_root=baseline)
        self.assertTrue(any("firmware.Firmware" in item and "baseline" in item for item in wrong_base.errors))
        (self.root / "Firmware/src/modules/tools/example/new.cpp").write_text("changed", encoding="utf-8")
        wrong_fork = validator.check_sources(lock_path, self.root, baseline_root=baseline)
        self.assertTrue(any("firmware.Firmware" in item and "fork" in item for item in wrong_fork.errors))

    def test_flashloader_source_digest_is_required(self):
        del self.lock["firmware"]["source_tree_sha256"]["flashloader"]
        self.assertTrue(any("firmware.flashloader" in item for item in self.check().errors))

    def test_dependency_root_can_be_separate_from_firmware_checkout(self):
        dependency_root = self.root / "external_sources"
        (dependency_root / "client").mkdir(parents=True)
        self.lock["dependencies"] = [{"name": "client", "commit": "c" * 40,
                                      "tree": "d" * 40, "path": "client",
                                      "license_file": "LICENSE"}]
        lock_path = self.root / "sources.lock.yaml"
        lock_path.write_text(json.dumps(self.lock), encoding="utf-8")
        report = validator.check_sources(lock_path, self.root, dependency_root=dependency_root)
        self.assertFalse(any("client.path" in item for item in report.errors))
        self.assertTrue(any("client.commit" in item for item in report.errors))

    def test_tree_digest_changes_with_content_and_path(self):
        source = self.root / "external_sources"
        source.mkdir()
        (source / "a.txt").write_bytes(b"hello\n")
        original = validator.digest_tree(source)
        (source / "a.txt").write_bytes(b"changed\n")
        self.assertNotEqual(original, validator.digest_tree(source))
        (source / "a.txt").write_bytes(b"hello\n")
        (source / "a.txt").rename(source / "b.txt")
        self.assertNotEqual(original, validator.digest_tree(source))

    def test_dependency_requires_content_digest(self):
        self.lock["dependencies"] = [{"name": "client", "commit": "c" * 40,
                                      "tree": "d" * 40, "path": "missing",
                                      "license_file": "LICENSE"}]
        self.assertTrue(any("client.source_tree_sha256" in item for item in self.check().errors))

    def test_unverified_dependency_patch_cannot_be_accepted(self):
        self.lock["dependencies"] = [{"name": "client", "path": "missing",
                                      "patches": [{"path": "change.patch"}]}]
        self.assertTrue(any("client.patches" in item for item in self.check().errors))

    def test_locked_patch_requires_scratch_and_verifies_before_acceptance(self):
        dependency = self.root / "client"
        dependency.mkdir()
        (dependency / "LICENSE").write_text("license\n", encoding="utf-8")
        patch_file = self.root / "change.patch"
        patch_file.write_text("patch\n", encoding="utf-8")
        entry = {"path": "change.patch", "sha256": "a" * 64,
                 "resulting_source_tree_sha256": "b" * 64, "qualification": "locked"}
        self.lock["dependencies"] = [{"name": "client", "path": "client", "patches": [entry],
                                      "source_tree_sha256": validator.digest_tree(dependency)}]
        lock_path = self.root / "sources.lock.yaml"
        lock_path.write_text(json.dumps(self.lock), encoding="utf-8")
        missing = validator.check_sources(lock_path, self.root)
        self.assertTrue(any("client.patches" in error for error in missing.errors))
        with patch.object(validator, "verify_patch_chain", return_value="b" * 64) as verify:
            report = validator.check_sources(lock_path, self.root, patch_work_root=self.root)
        verify.assert_called_once_with(dependency, self.root, [entry], self.root)
        self.assertFalse(any("client.patches" in error for error in report.errors))
        self.assertEqual("b" * 64, report.actual_digests["client.patched_source_tree_sha256"])

    def test_dependency_requires_explicit_patch_inventory(self):
        self.lock["dependencies"] = [{"name": "client", "path": "missing"}]
        self.assertTrue(any("client.patches" in item for item in self.check().errors))

    def test_missing_dependency_notice_is_rejected(self):
        path = self.root / "client"
        path.mkdir()
        (path / "LICENSE").write_text("license\n", encoding="utf-8")
        self.lock["dependencies"] = [{"name": "client", "path": "client", "commit": "c" * 40,
            "tree": "d" * 40, "license_file": "LICENSE", "license_and_notice_paths": ["LICENSE", "NOTICE"]}]
        self.assertTrue(any("client" in item and "NOTICE" in item for item in self.check().errors))

    def test_tree_digest_records_symlink_target_without_following_it(self):
        source = self.root / "links"
        source.mkdir()
        link = source / "link"
        link.symlink_to("first")
        first = validator.digest_tree(source)
        link.unlink()
        link.symlink_to("second")
        self.assertNotEqual(first, validator.digest_tree(source))

    def test_tree_digest_rejects_link_outside_hashed_source(self):
        source = self.root / "links"
        source.mkdir()
        (self.root / "outside.txt").write_text("unlocked input", encoding="utf-8")
        (source / "link").symlink_to("../outside.txt")
        with self.assertRaisesRegex(ValueError, "outside"):
            validator.digest_tree(source)

    def test_tree_digest_rejects_link_to_unhashed_git_metadata(self):
        source = self.root / "links"
        source.mkdir()
        (source / ".git").mkdir()
        (source / ".git/config").write_text("unlocked metadata", encoding="utf-8")
        (source / "link").symlink_to(".git/config")
        with self.assertRaisesRegex(ValueError, "metadata"):
            validator.digest_tree(source)

    def test_candidate_lock_cannot_be_accepted_for_a_build(self):
        self.lock["qualification"] = "candidate"
        self.assertTrue(any("qualification" in item for item in self.check().errors))

    def test_lock_requires_selected_compiler(self):
        self.lock["qualification"] = "locked"
        self.assertTrue(any("toolchain" in item for item in self.check().errors))

    def test_locked_toolchain_requires_actual_compiler_binary(self):
        self.lock["qualification"] = "locked"
        self.lock["toolchain"] = {"banner": "fixture compiler", "archive_sha256": "e" * 64,
                                  "compiler_sha256": "f" * 64}
        self.assertTrue(any("toolchain" in error and "compiler" in error and "required" in error
                            for error in self.check().errors))

    def test_toolchain_archive_must_be_present_and_match_its_digest(self):
        self.lock["qualification"] = "locked"
        self.lock["toolchain"] = {"banner": "fixture compiler",
                                  "archive_sha256": hashlib.sha256(b"original archive").hexdigest(),
                                  "compiler_sha256": "f" * 64}
        lock_path = self.root / "sources.lock.yaml"
        lock_path.write_text(json.dumps(self.lock), encoding="utf-8")
        missing = validator.check_sources(lock_path, self.root)
        self.assertTrue(any("toolchain.archive" in error and "required" in error for error in missing.errors))
        archive = self.root / "compiler-archive"
        archive.write_bytes(b"changed archive")
        changed = validator.check_sources(lock_path, self.root, toolchain_archive=archive)
        self.assertTrue(any("toolchain.archive_sha256" in error for error in changed.errors))
        archive.write_bytes(b"original archive")
        matching = validator.check_sources(lock_path, self.root, toolchain_archive=archive)
        self.assertFalse(any("toolchain.archive" in error for error in matching.errors))

    def test_compiler_digest_rejects_modified_executable(self):
        self.assertIn("compiler_path", inspect.signature(validator.check_sources).parameters)
        compiler = self.root / "fixture-compiler"
        compiler.write_bytes(b"compiler")
        self.lock["qualification"] = "locked"
        self.lock["toolchain"] = {"banner": "fixture compiler", "archive_sha256": "e" * 64,
                                  "compiler_sha256": "f" * 64}
        lock_path = self.root / "sources.lock.yaml"
        lock_path.write_text(json.dumps(self.lock), encoding="utf-8")
        report = validator.check_sources(lock_path, self.root, compiler_path=compiler)
        self.assertTrue(any("toolchain.compiler_sha256" in error for error in report.errors))

    def test_toolchain_tree_rejects_missing_and_modified_files(self):
        toolchain_root = self.root / "compiler-tree"
        toolchain_root.mkdir()
        (toolchain_root / "linker").write_bytes(b"original linker")
        self.lock["toolchain"] = {"banner": "fixture compiler", "archive_sha256": "e" * 64,
                                  "compiler_sha256": "f" * 64,
                                  "tree_sha256": validator.digest_tree(toolchain_root)}
        lock_path = self.root / "sources.lock.yaml"
        lock_path.write_text(json.dumps(self.lock), encoding="utf-8")
        missing = validator.check_sources(lock_path, self.root)
        self.assertTrue(any("toolchain.tree" in error and "required" in error for error in missing.errors))
        (toolchain_root / "linker").write_bytes(b"changed linker")
        changed = validator.check_sources(lock_path, self.root, toolchain_root=toolchain_root)
        self.assertTrue(any("toolchain.tree_sha256" in error for error in changed.errors))
        (toolchain_root / "linker").write_bytes(b"original linker")
        matching = validator.check_sources(lock_path, self.root, toolchain_root=toolchain_root)
        self.assertFalse(any("toolchain.tree" in error for error in matching.errors))

    def test_compiler_must_belong_to_checked_toolchain(self):
        toolchain_root = self.root / "compiler-tree"
        toolchain_root.mkdir()
        (toolchain_root / "compiler").write_bytes(b"compiler")
        outside = self.root / "outside-compiler"
        outside.write_bytes(b"compiler")
        self.lock["toolchain"] = {"banner": "fixture compiler", "archive_sha256": "e" * 64,
                                  "compiler_sha256": hashlib.sha256(b"compiler").hexdigest(),
                                  "tree_sha256": validator.digest_tree(toolchain_root)}
        lock_path = self.root / "sources.lock.yaml"
        lock_path.write_text(json.dumps(self.lock), encoding="utf-8")
        wrong = validator.check_sources(lock_path, self.root, compiler_path=outside, toolchain_root=toolchain_root)
        self.assertTrue(any("toolchain.compiler" in error and "installation" in error for error in wrong.errors))
        correct = validator.check_sources(lock_path, self.root, compiler_path=toolchain_root / "compiler", toolchain_root=toolchain_root)
        self.assertFalse(any("toolchain.compiler" in error for error in correct.errors))

    def test_lock_requires_agent_and_client_sources(self):
        self.lock["qualification"] = "locked"
        self.assertTrue(any("required dependency" in item for item in self.check().errors))

    def test_lock_requires_client_core_libraries(self):
        self.assertTrue(any("required dependency mcu_ws/uros/rclc" in item for item in self.check().errors))
        self.assertTrue(any("required dependency mcu_ws/eProsima/Micro-CDR" in item for item in self.check().errors))

    def test_malformed_dependency_name_is_a_validation_error(self):
        self.lock["dependencies"] = [{"name": ["not", "a", "name"]}]
        self.assertTrue(any("name" in item for item in self.check().errors))

    def test_matching_sources_accept_content_and_reject_changes(self):
        names = ("mcu_ws/uros/rmw_microxrcedds", "mcu_ws/eProsima/Micro-XRCE-DDS-Client",
                 "host/micro-ROS-Agent", "host/Micro-XRCE-DDS-Agent", "mcu_ws/uros/rclc",
                 "mcu_ws/uros/rcl", "mcu_ws/uros/rcutils", "mcu_ws/eProsima/Micro-CDR")
        self.lock["qualification"] = "locked"
        self.lock["firmware"]["repository"] = "https://example.org/firmware.git"
        self.lock["board_sources"] = {"repository": "https://example.org/board.git",
                                      "commit": "c" * 40, "prime2660_tree": "d" * 40,
                                      "prime2590_tree": "e" * 40}
        archive = self.root / "fixture-archive"
        archive.write_bytes(b"fixture archive")
        toolchain_root = self.root / "fixture-toolchain"
        toolchain_root.mkdir()
        compiler = toolchain_root / "fixture-compiler"
        compiler.write_bytes(b"fixture compiler")
        (toolchain_root / "linker").write_bytes(b"fixture linker")
        self.lock["toolchain"] = {"banner": "fixture compiler", "archive_sha256": hashlib.sha256(b"fixture archive").hexdigest(),
                                  "compiler_sha256": hashlib.sha256(b"fixture compiler").hexdigest(),
                                  "tree_sha256": validator.digest_tree(toolchain_root)}
        for index, name in enumerate(names):
            path = self.root / "deps" / str(index)
            path.mkdir(parents=True)
            (path / "LICENSE").write_text("license\n", encoding="utf-8")
            self.lock["dependencies"].append({"name": name, "path": f"deps/{index}",
                "commit": "c" * 40, "tree": "d" * 40, "license_file": "LICENSE",
                "license_and_notice_paths": ["LICENSE"], "patches": [], "repository": "https://example.org/dependency.git",
                "source_tree_sha256": "c5604833e5bd985d5a8970b86c02f4a72271b40686a14261fcf9d852fbcee67c"})

        def fake_git(root, expression):
            is_firmware = root == self.root
            if root == self.root / "board":
                return {"HEAD^{commit}": "c" * 40, "HEAD:V2_P11_Prime2660": "d" * 40,
                        "HEAD:V2_P12_Prime2590": "e" * 40}.get(expression)
            return ("a" if is_firmware else "c") * 40 if expression == "HEAD^{commit}" else ("b" if is_firmware else "d") * 40

        lock_path = self.root / "sources.lock.yaml"
        lock_path.write_text(json.dumps(self.lock), encoding="utf-8")
        with patch.object(validator, "_git_value", side_effect=fake_git), \
             patch.object(validator.subprocess, "run", return_value=subprocess.CompletedProcess([], 0, "", "")):
            self.assertEqual([], validator.check_sources(lock_path, self.root, board_root=self.root / "board", compiler_path=compiler, toolchain_archive=archive, toolchain_root=toolchain_root).errors)
            (self.root / "deps/0/LICENSE").write_text("changed\n", encoding="utf-8")
            self.assertTrue(any("source contents differ" in item for item in self.check().errors))


if __name__ == "__main__":
    unittest.main()
