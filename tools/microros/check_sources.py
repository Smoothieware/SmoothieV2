#!/usr/bin/env python3
"""Validate immutable source identities and module coverage without network access.

The lock is JSON, which is also valid YAML. No external YAML parser is needed.
Source availability and actual digests are checked, not merely declared.
"""

import csv
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import sys
from typing import NamedTuple


class ValidationReport(NamedTuple):
    errors: list[str]
    warnings: list[str]
    actual_digests: dict[str, str]


def digest_tree(root: Path) -> str:
    """Hash paths, executable bits and file content, excluding Git metadata."""
    root = Path(root)
    resolved_root = root.resolve()
    entries = []

    def record_symlink(path: Path) -> None:
        try:
            target = path.resolve()
        except RuntimeError as exc:
            raise ValueError(f"source tree contains a symlink loop: {path}") from exc
        if not target.is_relative_to(resolved_root):
            raise ValueError(f"source tree symlink points outside its root: {path}")
        if ".git" in target.relative_to(resolved_root).parts:
            raise ValueError(f"source tree symlink points to excluded Git metadata: {path}")
        entries.append([path.relative_to(root).as_posix(), "symlink", os.readlink(path)])

    for directory, directories, files in os.walk(root, followlinks=False):
        directories[:] = sorted(name for name in directories if name != ".git")
        for name in list(directories):
            path = Path(directory) / name
            if path.is_symlink():
                record_symlink(path)
                directories.remove(name)
        for name in sorted(files):
            path = Path(directory) / name
            if path.is_symlink():
                record_symlink(path)
                continue
            if not path.is_file():
                raise ValueError(f"source tree contains non-regular file: {path}")
            content = hashlib.sha256()
            with path.open("rb") as stream:
                for block in iter(lambda: stream.read(1024 * 1024), b""):
                    content.update(block)
            entries.append([path.relative_to(root).as_posix(), "file", bool(path.stat().st_mode & 0o111), content.hexdigest()])
    entries.sort(key=lambda item: item[0])
    encoded = json.dumps(entries, ensure_ascii=True, separators=(",", ":")).encode("utf-8")
    return hashlib.sha256(encoded).hexdigest()


def _relative_file(root: Path, value: object) -> Path | None:
    if not isinstance(value, str) or not value:
        return None
    candidate = (root / value).resolve()
    if not candidate.is_relative_to(root.resolve()) or not candidate.is_file():
        return None
    return candidate


def verify_patch_chain(base: Path, patch_root: Path, patches: list[dict], work_root: Path) -> str:
    """Apply locked patches in disposable scratch, verifying every resulting tree."""
    base, patch_root, work_root = Path(base), Path(patch_root), Path(work_root)
    if not base.is_dir() or not patch_root.is_dir() or not work_root.is_dir():
        raise ValueError("patch verification requires existing source, patch and scratch directories")
    if work_root.resolve().is_relative_to(base.resolve()):
        raise ValueError("patch scratch must be outside the source tree")
    original = digest_tree(base)
    with tempfile.TemporaryDirectory(prefix="microros-patch-", dir=work_root) as temporary:
        working = Path(temporary) / "source"
        shutil.copytree(base, working, symlinks=True, ignore=shutil.ignore_patterns(".git"))
        if digest_tree(working) != original:
            raise ValueError("source changed while creating patch snapshot")
        for entry in patches:
            if not isinstance(entry, dict) or entry.get("qualification") != "locked":
                raise ValueError("patch is not locked")
            path = _relative_file(patch_root, entry.get("path"))
            expected = entry.get("sha256")
            result = entry.get("resulting_source_tree_sha256")
            if path is None or not isinstance(expected, str) or not re.fullmatch(r"[0-9a-f]{64}", expected):
                raise ValueError("invalid patch path or hash")
            if not isinstance(result, str) or not re.fullmatch(r"[0-9a-f]{64}", result):
                raise ValueError("invalid resulting tree hash")
            patch_bytes = path.read_bytes()
            if hashlib.sha256(patch_bytes).hexdigest() != expected:
                raise ValueError("patch hash mismatch")
            applied = subprocess.run(["git", "apply", "--no-index", "--whitespace=nowarn", "-"],
                                     cwd=working, input=patch_bytes, capture_output=True, check=False)
            if applied.returncode:
                raise ValueError("patch does not apply: " + applied.stderr.decode(errors="replace").strip())
            if any(".git" in path.relative_to(working).parts for path in working.rglob("*")):
                raise ValueError("patch creates excluded Git metadata")
            if digest_tree(working) != result:
                raise ValueError("patched source tree hash mismatch")
        if digest_tree(base) != original:
            raise ValueError("base source changed during patch verification")
        return digest_tree(working)


def _git_value(root: Path, expression: str) -> str | None:
    top = subprocess.run(["git", "-C", str(root), "rev-parse", "--show-toplevel"],
                         capture_output=True, text=True, check=False)
    if top.returncode != 0 or Path(top.stdout.strip()).resolve() != root.resolve():
        return None
    result = subprocess.run(["git", "-C", str(root), "rev-parse", "--verify", expression],
                            capture_output=True, text=True, check=False)
    return result.stdout.strip() if result.returncode == 0 else None


def check_sources(lock_path: Path, source_root: Path, *, dependency_root: Path | None = None,
                  baseline_root: Path | None = None, board_root: Path | None = None,
                  patch_work_root: Path | None = None, compiler_path: Path | None = None,
                  toolchain_archive: Path | None = None, toolchain_root: Path | None = None) -> ValidationReport:
    errors: list[str] = []
    warnings: list[str] = []
    digests: dict[str, str] = {}
    try:
        lock = json.loads(Path(lock_path).read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        return ValidationReport([f"lock: cannot read JSON-compatible YAML: {exc}"], warnings, digests)
    if not isinstance(lock, dict) or lock.get("schema") != 1:
        return ValidationReport(["lock: expected schema 1 object"], warnings, digests)
    board = lock.get("board_sources")
    if not isinstance(board, dict):
        errors.append("board_sources: both Prime board source identities are required")
    else:
        if not isinstance(board.get("repository"), str) or not board["repository"].strip():
            errors.append("board_sources.repository: source origin is required")
        for field in ("commit", "prime2660_tree", "prime2590_tree"):
            if not isinstance(board.get(field), str) or not re.fullmatch(r"[0-9a-f]{40}", board[field]):
                errors.append(f"board_sources.{field}: expected immutable 40-character Git identity")
        if board_root is None:
            message = "board_sources: board checkout is required to verify declared identities"
            (errors if lock.get("qualification") == "locked" else warnings).append(message)
        else:
            board_root = Path(board_root)
            for field, expression in (("commit", "HEAD^{commit}"),
                                      ("prime2660_tree", "HEAD:V2_P11_Prime2660"),
                                      ("prime2590_tree", "HEAD:V2_P12_Prime2590")):
                actual = _git_value(board_root, expression)
                if actual is None or actual != board.get(field):
                    errors.append(f"board_sources.{field}: checkout identity differs from lock")
                else:
                    digests[f"board_sources.{field}"] = actual
            try:
                status = subprocess.run(["git", "-C", str(board_root), "status", "--porcelain=v1",
                                         "--untracked-files=all", "--", "V2_P11_Prime2660",
                                         "V2_P12_Prime2590"], capture_output=True, text=True, check=False)
                if status.returncode != 0 or status.stdout:
                    errors.append("board_sources: board checkout has changes or cannot be inspected")
            except OSError as exc:
                errors.append(f"board_sources: cannot inspect board checkout: {exc}")
    if lock.get("qualification") != "locked":
        errors.append("qualification: candidate or missing lock cannot authorize a build")
    toolchain = lock.get("toolchain")
    if not isinstance(toolchain, dict) or not isinstance(toolchain.get("banner"), str) or not toolchain["banner"]:
        errors.append("toolchain.banner: a selected compiler is required")
    if not isinstance(toolchain, dict) or not isinstance(toolchain.get("archive_sha256"), str) or not re.fullmatch(r"[0-9a-f]{64}", toolchain["archive_sha256"]):
        errors.append("toolchain.archive_sha256: a verified compiler archive digest is required")
    if toolchain_archive is None:
        errors.append("toolchain.archive: actual compiler archive is required")
    else:
        try:
            with Path(toolchain_archive).open("rb") as stream:
                archive_digest = hashlib.file_digest(stream, "sha256").hexdigest()
            digests["toolchain.archive_sha256"] = archive_digest
            if not isinstance(toolchain, dict) or archive_digest != toolchain.get("archive_sha256"):
                errors.append("toolchain.archive_sha256: compiler archive differs from lock")
        except (OSError, ValueError) as exc:
            errors.append(f"toolchain.archive: cannot read compiler archive: {exc}")
    tree_digest = toolchain.get("tree_sha256") if isinstance(toolchain, dict) else None
    if not isinstance(tree_digest, str) or not re.fullmatch(r"[0-9a-f]{64}", tree_digest):
        errors.append("toolchain.tree_sha256: a compiler installation digest is required")
    if toolchain_root is None:
        errors.append("toolchain.tree: compiler installation is required")
    else:
        try:
            if not Path(toolchain_root).is_dir():
                raise ValueError("installation is not a directory")
            actual_tree = digest_tree(Path(toolchain_root))
            digests["toolchain.tree_sha256"] = actual_tree
            if actual_tree != tree_digest:
                errors.append("toolchain.tree_sha256: compiler installation differs from lock")
        except (OSError, ValueError) as exc:
            errors.append(f"toolchain.tree: cannot inspect compiler installation: {exc}")
    compiler_digest = toolchain.get("compiler_sha256") if isinstance(toolchain, dict) else None
    if not isinstance(compiler_digest, str) or not re.fullmatch(r"[0-9a-f]{64}", compiler_digest):
        errors.append("toolchain.compiler_sha256: a compiler executable digest is required")
    if compiler_path is None:
        errors.append("toolchain.compiler: actual compiler executable is required")
    else:
        try:
            if toolchain_root is not None and not Path(compiler_path).resolve().is_relative_to(Path(toolchain_root).resolve()):
                errors.append("toolchain.compiler: compiler is outside the checked installation")
            with Path(compiler_path).open("rb") as stream:
                digest = hashlib.file_digest(stream, "sha256").hexdigest()
            digests["toolchain.compiler_sha256"] = digest
            if digest != compiler_digest:
                errors.append("toolchain.compiler_sha256: compiler executable differs from lock")
        except (OSError, ValueError) as exc:
            errors.append(f"toolchain.compiler: cannot read compiler executable: {exc}")
    firmware = lock.get("firmware")
    if not isinstance(firmware, dict):
        return ValidationReport(["firmware: missing source identity"], warnings, digests)
    if not isinstance(firmware.get("repository"), str) or not firmware["repository"].strip():
        errors.append("firmware.repository: source origin is required")
    for field in ("commit", "tree"):
        value = firmware.get(field)
        if not isinstance(value, str) or not re.fullmatch(r"[0-9a-f]{40}", value):
            errors.append(f"firmware.{field}: expected immutable 40-character Git identity")
    license_path = _relative_file(Path(source_root), firmware.get("license_file"))
    license_digest = firmware.get("license_sha256")
    if not isinstance(license_digest, str) or not re.fullmatch(r"[0-9a-f]{64}", license_digest):
        errors.append("firmware.license_sha256: expected SHA-256 digest")
    if license_path is None:
        errors.append("firmware.license_file: missing or outside source root")
    else:
        digests["firmware.license_file"] = hashlib.sha256(license_path.read_bytes()).hexdigest()
        if digests["firmware.license_file"] != license_digest:
            errors.append("firmware.license_sha256: license contents differ from lock")
    source_files = firmware.get("source_file_sha256")
    name = "tools/dfu.py"
    expected = source_files.get(name) if isinstance(source_files, dict) else None
    source_file = _relative_file(Path(source_root), name)
    if not isinstance(expected, str) or not re.fullmatch(r"[0-9a-f]{64}", expected):
        errors.append(f"firmware.{name}: expected source file SHA-256 digest")
    if source_file is None:
        errors.append(f"firmware.{name}: source file missing or outside source root")
    else:
        try:
            actual = hashlib.sha256(source_file.read_bytes()).hexdigest()
            digests[f"firmware.{name}.source_file_sha256"] = actual
            if actual != expected:
                errors.append(f"firmware.{name}: source contents differ from lock")
        except OSError as exc:
            errors.append(f"firmware.{name}: cannot hash source file: {exc}")
    source_trees = firmware.get("source_tree_sha256")
    fork_trees = firmware.get("fork_source_tree_sha256", {})
    if not isinstance(fork_trees, dict) or not set(fork_trees).issubset({"Firmware", "flashloader"}):
        errors.append("firmware.fork_source_tree_sha256: expected a map of known source trees")
        fork_trees = {}
    for name in ("Firmware", "flashloader"):
        expected = source_trees.get(name) if isinstance(source_trees, dict) else None
        if not isinstance(expected, str) or not re.fullmatch(r"[0-9a-f]{64}", expected):
            errors.append(f"firmware.{name}: expected source tree SHA-256 digest")
            continue
        directory = Path(source_root) / name
        if not directory.is_dir() or not directory.resolve().is_relative_to(Path(source_root).resolve()):
            errors.append(f"firmware.{name}: source tree missing or outside source root")
            continue
        try:
            actual = digest_tree(directory)
            digests[f"firmware.{name}.source_tree_sha256"] = actual
            if name in fork_trees:
                fork_expected = fork_trees[name]
                if not isinstance(fork_expected, str) or not re.fullmatch(r"[0-9a-f]{64}", fork_expected):
                    errors.append(f"firmware.{name}: invalid fork source tree digest")
                elif actual != fork_expected:
                    errors.append(f"firmware.{name}: fork source contents differ from lock")
                baseline = Path(baseline_root) / name if baseline_root is not None else None
                if baseline is None or not baseline.is_dir() or not baseline.resolve().is_relative_to(Path(baseline_root).resolve()):
                    errors.append(f"firmware.{name}: baseline source tree is required")
                else:
                    base_actual = digest_tree(baseline)
                    digests[f"firmware.{name}.baseline_source_tree_sha256"] = base_actual
                    if base_actual != expected:
                        errors.append(f"firmware.{name}: baseline source contents differ from lock")
            elif actual != expected:
                errors.append(f"firmware.{name}: source contents differ from lock")
        except (OSError, ValueError) as exc:
            errors.append(f"firmware.{name}: cannot hash source tree: {exc}")
    actual_commit = _git_value(Path(source_root), "HEAD^{commit}")
    actual_tree = _git_value(Path(source_root), "HEAD^{tree}")
    if actual_commit is None:
        errors.append("firmware: source root has no Git checkout; revision not verified")
    else:
        digests["firmware.commit"] = actual_commit
        digests["firmware.tree"] = actual_tree or ""
        for field, actual in (("commit", actual_commit), ("tree", actual_tree)):
            if firmware.get(field) != actual:
                errors.append(f"firmware.{field}: checkout identity differs from lock")
    dependencies = lock.get("dependencies")
    dependency_root = Path(dependency_root) if dependency_root is not None else Path(source_root)
    if not isinstance(dependencies, list) or not dependencies:
        errors.append("dependencies: expected a nonempty list of pinned sources")
    else:
        seen_names: set[str] = set()
        for index, dep in enumerate(dependencies):
            if not isinstance(dep, dict):
                errors.append(f"dependencies[{index}]: expected object")
                continue
            name = dep.get("name")
            if not isinstance(name, str) or not name:
                errors.append(f"dependencies[{index}].name: expected nonempty string")
                name = f"[{index}]"
            elif name in seen_names:
                errors.append(f"dependency {name}: duplicate name")
            else:
                seen_names.add(name)
            if not isinstance(dep.get("repository"), str) or not dep["repository"].strip():
                errors.append(f"dependency {name}.repository: source origin is required")
            if "patches" not in dep:
                errors.append(f"dependency {name}.patches: explicit patch inventory required")
            elif not isinstance(dep["patches"], list):
                errors.append(f"dependency {name}.patches: expected list")
            elif dep["patches"] and patch_work_root is None:
                errors.append(f"dependency {name}.patches: isolated patch scratch directory required")
            for field in ("commit", "tree"):
                value = dep.get(field)
                if not isinstance(value, str) or not re.fullmatch(r"[0-9a-f]{40}", value):
                    errors.append(f"dependency {name}.{field}: expected immutable Git identity")
            expected_digest = dep.get("source_tree_sha256")
            if not isinstance(expected_digest, str) or not re.fullmatch(r"[0-9a-f]{64}", expected_digest):
                errors.append(f"dependency {name}.source_tree_sha256: expected SHA-256 digest")
            path = dep.get("path")
            dep_root = (dependency_root / path).resolve() if isinstance(path, str) else None
            if dep_root is None or not dep_root.is_relative_to(dependency_root.resolve()) or not dep_root.is_dir():
                errors.append(f"dependency {name}.path: missing or outside dependency root")
                continue
            for field, expression in (("commit", "HEAD^{commit}"), ("tree", "HEAD^{tree}")):
                actual = _git_value(dep_root, expression)
                if actual != dep.get(field):
                    errors.append(f"dependency {name}.{field}: checkout identity differs from lock")
                if actual:
                    digests[f"{name}.{field}"] = actual
            try:
                actual_digest = digest_tree(dep_root)
                digests[f"{name}.source_tree_sha256"] = actual_digest
                if actual_digest != expected_digest:
                    errors.append(f"dependency {name}.source_tree_sha256: source contents differ from lock")
                elif isinstance(dep.get("patches"), list) and dep["patches"]:
                    if patch_work_root is not None:
                        try:
                            digests[f"{name}.patched_source_tree_sha256"] = verify_patch_chain(
                                dep_root, Path(source_root), dep["patches"], Path(patch_work_root))
                        except (OSError, ValueError) as exc:
                            errors.append(f"dependency {name}.patches: {exc}")
            except (OSError, ValueError) as exc:
                errors.append(f"dependency {name}.source_tree_sha256: {exc}")
            if _relative_file(dep_root, dep.get("license_file")) is None:
                errors.append(f"dependency {name}.license_file: missing or outside dependency")
            notices = dep.get("license_and_notice_paths")
            if not isinstance(notices, list) or not notices:
                errors.append(f"dependency {name}.license_and_notice_paths: expected nonempty list")
            else:
                if dep.get("license_file") not in notices:
                    errors.append(f"dependency {name}.license_and_notice_paths: license file not listed")
                for notice in notices:
                    if _relative_file(dep_root, notice) is None:
                        errors.append(f"dependency {name}.license_and_notice_paths: missing or outside dependency: {notice!r}")
    present = {dep["name"] for dep in dependencies if isinstance(dep, dict) and isinstance(dep.get("name"), str)} if isinstance(dependencies, list) else set()
    required = {"mcu_ws/uros/rmw_microxrcedds", "mcu_ws/eProsima/Micro-XRCE-DDS-Client",
                "host/micro-ROS-Agent", "host/Micro-XRCE-DDS-Agent", "mcu_ws/uros/rclc",
                "mcu_ws/uros/rcl", "mcu_ws/uros/rcutils", "mcu_ws/eProsima/Micro-CDR"}
    for missing in sorted(required - present):
        errors.append(f"required dependency {missing}: missing from lock")
    families = lock.get("source_families")
    if not isinstance(families, list) or not all(isinstance(item, str) for item in families):
        errors.append("source_families: expected list of relative paths")
        families = []
    module_root = Path(source_root) / "Firmware/src/modules"
    if not module_root.is_dir():
        errors.append("source_families: module source directory missing")
    else:
        actual_families: set[str] = set()
        for path in sorted(module_root.rglob("*")):
            if not path.is_dir():
                continue
            relative = path.relative_to(source_root).as_posix()
            actual_families.add(relative)
            if relative not in families:
                errors.append(f"source_families: unclassified {relative}")
        for relative in sorted(set(families) - actual_families):
            errors.append(f"source_families: missing source directory {relative}")
    inventory_path = Path(source_root) / "documentation/micro-ros/source-inventory.csv"
    inventory_paths: set[str] = set()
    try:
        with inventory_path.open(newline="", encoding="utf-8") as stream:
            reader = csv.DictReader(stream, strict=True)
            expected_fields = ["source_path", "family", "status", "evidence_or_reason"]
            if reader.fieldnames != expected_fields:
                errors.append("source-inventory: invalid column names")
            else:
                for row in reader:
                    path = row.get("source_path")
                    if not isinstance(path, str) or not path.strip():
                        errors.append(f"source-inventory: missing path on line {reader.line_num}")
                        continue
                    if path in inventory_paths:
                        errors.append(f"source-inventory: duplicate source path {path}")
                    inventory_paths.add(path)
                    if None in row or any(not isinstance(row.get(field), str) or not row[field].strip()
                                          for field in expected_fields):
                        errors.append(f"source-inventory: incomplete classification for {path}")
                for family in sorted(set(families) - inventory_paths):
                    errors.append(f"source-inventory: unclassified {family}")
    except (OSError, UnicodeError, csv.Error) as exc:
        errors.append(f"source-inventory: cannot read inventory: {exc}")
    return ValidationReport(errors, warnings, digests)


def main() -> int:
    args = sys.argv[1:]
    baseline_root = None
    board_root = None
    patch_work_root = None
    compiler_path = None
    toolchain_archive = None
    toolchain_root = None
    usage = "usage: check_sources.py LOCK SOURCE_ROOT [DEPENDENCY_ROOT] [--baseline-root PATH] [--board-root PATH] [--patch-work-root PATH] [--compiler PATH] [--toolchain-archive PATH] [--toolchain-root PATH]"
    for flag in ("--baseline-root", "--board-root", "--patch-work-root", "--compiler", "--toolchain-archive", "--toolchain-root"):
        if flag in args:
            index = args.index(flag)
            if index + 1 >= len(args) or args[index + 1].startswith("--") or flag in args[index + 2:]:
                print(usage, file=sys.stderr)
                return 2
            if flag == "--baseline-root":
                baseline_root = Path(args[index + 1])
            elif flag == "--board-root":
                board_root = Path(args[index + 1])
            elif flag == "--patch-work-root":
                patch_work_root = Path(args[index + 1])
            elif flag == "--compiler":
                compiler_path = Path(args[index + 1])
            elif flag == "--toolchain-archive":
                toolchain_archive = Path(args[index + 1])
            else:
                toolchain_root = Path(args[index + 1])
            del args[index:index + 2]
    if len(args) not in (2, 3):
        print(usage, file=sys.stderr)
        return 2
    dependency_root = Path(args[2]) if len(args) == 3 else None
    report = check_sources(Path(args[0]), Path(args[1]), dependency_root=dependency_root,
                           baseline_root=baseline_root, board_root=board_root, patch_work_root=patch_work_root,
                           compiler_path=compiler_path, toolchain_archive=toolchain_archive,
                           toolchain_root=toolchain_root)
    print(json.dumps(report._asdict(), indent=2, sort_keys=True))
    return int(bool(report.errors))


if __name__ == "__main__":
    raise SystemExit(main())
