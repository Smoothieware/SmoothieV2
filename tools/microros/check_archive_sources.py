#!/usr/bin/env python3
"""Check archived dependency Git trees without extraction or qualification.

This verifies bytes and Git modes against recorded tree identities. It does not
prove commit ancestry, licenses, dependency closure or a locked build profile.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import sys
import tarfile


def object_hash(kind: bytes, content: bytes) -> bytes:
    return hashlib.sha1(kind + b" " + str(len(content)).encode() + b"\0" + content).digest()


def git_tree(entries: dict) -> bytes:
    result = bytearray()
    for name, value in sorted(entries.items(), key=lambda item:
                              os.fsencode(item[0]) + (b"/" if isinstance(item[1], dict) else b"")):
        if isinstance(value, dict):
            mode, digest = b"40000", git_tree(value)
        else:
            mode, digest = value
        result.extend(mode + b" " + os.fsencode(name) + b"\0" + digest)
    return object_hash(b"tree", result)


def canonical_path(name: str) -> tuple:
    path = PurePosixPath(name)
    if path.is_absolute() or ".." in path.parts or not path.parts:
        raise ValueError("unsafe archive or dependency path: " + name)
    return path.parts


def verify_archive(archive: Path, expected_sha256: str, dependencies: list) -> list:
    if not dependencies:
        raise ValueError("empty dependency inventory")
    with Path(archive).open("rb") as source:
        if hashlib.file_digest(source, "sha256").hexdigest() != expected_sha256:
            raise ValueError("archive hash mismatch")
        source.seek(0)
        roots = {}
        for dependency in dependencies:
            parts = canonical_path(dependency["path"])
            if parts in roots:
                raise ValueError("duplicate dependency path")
            roots[parts] = {}
        seen = set()
        with tarfile.open(fileobj=source, mode="r|*") as contents:
            for member in contents:
                parts = canonical_path(member.name)
                if parts in seen:
                    raise ValueError("duplicate archive member: " + member.name)
                seen.add(parts)
                if not (member.isdir() or member.isreg() or member.issym()):
                    raise ValueError("unsupported archive member: " + member.name)
                if member.isdir():
                    continue  # Git stores no empty directories.
                if member.issym():
                    mode, digest = b"120000", object_hash(b"blob", os.fsencode(member.linkname))
                else:
                    mode = b"100755" if member.mode & 0o111 else b"100644"
                    digest_state = hashlib.sha1(b"blob " + str(member.size).encode() + b"\0")
                    with contents.extractfile(member) as data:
                        for chunk in iter(lambda: data.read(1024 * 1024), b""):
                            digest_state.update(chunk)
                    digest = digest_state.digest()
                for prefix, tree in roots.items():
                    if parts[:len(prefix)] != prefix:
                        continue
                    relative = parts[len(prefix):]
                    if not relative:
                        raise ValueError("dependency root is a file")
                    for directory in relative[:-1]:
                        tree = tree.setdefault(directory, {})
                        if not isinstance(tree, dict):
                            raise ValueError("archive file/directory collision")
                    if relative[-1] in tree:
                        raise ValueError("archive file/directory collision")
                    tree[relative[-1]] = (mode, digest)
        result = []
        for dependency in dependencies:
            tree = roots[canonical_path(dependency["path"])]
            if not tree:
                raise ValueError("missing dependency: " + dependency["name"])
            actual = git_tree(tree).hex()
            if actual != dependency["tree"]:
                raise ValueError("tree mismatch: " + dependency["name"])
            result.append({"name": dependency["name"], "path": dependency["path"], "tree": actual})
        return result


def select_workspaces(dependencies: list, workspaces) -> list:
    """Keep every locked dependency inside the named workspaces (all if None)."""
    if workspaces is None:
        return dependencies
    selected = [d for d in dependencies if d["name"].split("/", 1)[0] in workspaces]
    for workspace in workspaces:
        if not any(d["name"].split("/", 1)[0] == workspace for d in selected):
            raise ValueError("no locked dependency in workspace " + workspace)
    return selected


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, required=True)
    parser.add_argument("--lock", type=Path, required=True)
    parser.add_argument("--workspace", action="append",
                        help="check only these top-level workspaces (repeatable); each must be complete")
    args = parser.parse_args()
    try:
        lock = json.loads(args.lock.read_text())
        results = verify_archive(args.archive, lock["historical_archive_sha256"],
                                 select_workspaces(lock["dependencies"], args.workspace))
        for result in results:
            print(json.dumps({"type": "result", **result}))
        print(json.dumps({"type": "summary", "dependency_trees": len(results),
                          "status": "matched", "qualification": "unchanged"}))
    except (OSError, ValueError, KeyError, TypeError, tarfile.TarError) as error:
        print(json.dumps({"type": "error", "message": str(error)}))
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
