#!/usr/bin/env python3
"""Detect drift in observed native tools without promoting qualification.

Success means the recorded subset still matches. It does not qualify missing
headers, system inputs, the compiler profile or the separate Agent build.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys


def check_native_host(lock: object, package_versions: dict) -> list[str]:
    errors = []
    if not isinstance(lock, dict) or lock.get("schema") != 1:
        return ["invalid native host manifest schema"]
    if lock.get("qualification") not in ("candidate", "locked"):
        errors.append("invalid native host qualification")

    def check_file(entry: object, label: str) -> None:
        if not isinstance(entry, dict):
            errors.append("invalid " + label)
            return
        path, expected = entry.get("path"), entry.get("sha256")
        if (not isinstance(path, str) or not Path(path).is_absolute() or
                not isinstance(expected, str) or not re.fullmatch("[0-9a-f]{64}", expected)):
            errors.append("invalid " + label + " path or hash")
            return
        try:
            with Path(path).open("rb") as source:
                actual = hashlib.file_digest(source, "sha256").hexdigest()
            if actual != expected:
                errors.append(label + " hash mismatch: " + path)
        except OSError as error:
            errors.append(label + " cannot read " + path + ": " + str(error))

    for section in ("tools", "files", "packages"):
        entries = lock.get(section)
        if not isinstance(entries, list) or not entries:
            errors.append("invalid or empty " + section)
            continue
        for entry in entries:
            if section == "files":
                check_file(entry, "file")
            elif section == "tools":
                check_file(entry, "tool")
                if not isinstance(entry, dict):
                    continue
                path, resolved = entry.get("path"), entry.get("resolved")
                if not isinstance(path, str) or not isinstance(resolved, str):
                    errors.append("invalid tool resolved path")
                    continue
                try:
                    if str(Path(path).resolve(strict=True)) != resolved:
                        errors.append("tool resolved path mismatch: " + path)
                except (OSError, RuntimeError) as error:
                    errors.append("tool cannot resolve " + path + ": " + str(error))
            else:
                if (not isinstance(entry, dict) or
                        not all(isinstance(entry.get(key), str) and entry[key]
                                for key in ("name", "version", "architecture"))):
                    errors.append("invalid package entry")
                    continue
                if package_versions.get(entry["name"]) != (entry["version"], entry["architecture"]):
                    errors.append("package mismatch: " + entry["name"])
    return errors


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--lock", type=Path, required=True)
    args = parser.parse_args()
    try:
        lock = json.loads(args.lock.read_text())
        result = subprocess.run(["dpkg-query", "-W", "-f=${binary:Package}\t${Version}\t${Architecture}\n"],
                                text=True, capture_output=True, check=True)
        packages = {}
        for line in result.stdout.splitlines():
            name, version, architecture = line.split("\t")
            if name in packages:
                raise ValueError("duplicate installed package: " + name)
            packages[name] = (version, architecture)
        errors = check_native_host(lock, packages)
    except (OSError, ValueError, subprocess.SubprocessError) as error:
        print(json.dumps({"type": "error", "message": str(error)}))
        return 1
    print(json.dumps({"type": "summary", "observed_inputs_match": not errors, "errors": errors,
                      "qualification": lock.get("qualification") if isinstance(lock, dict) else None,
                      "unverified": lock.get("unverified") if isinstance(lock, dict) else None}))
    return int(bool(errors))


if __name__ == "__main__":
    sys.exit(main())
