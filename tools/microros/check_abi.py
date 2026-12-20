#!/usr/bin/env python3
"""Check ARM readelf archive attributes against the candidate Prime ABI.

This is an attribute check, not an integrated-link or runtime qualification.
Input must be the complete output of arm-none-eabi-readelf -A ARCHIVE.
"""

import json
import re
import sys
from collections import Counter
from pathlib import Path


EXPECTED = {
    "Tag_CPU_arch": "v7E-M",
    "Tag_FP_arch": "FPv5/FP-D16 for ARMv8",
    "Tag_ABI_VFP_args": "VFP registers",
    "Tag_ABI_enum_size": "small",
}


def check_archive_attributes(output: str, members: list[str]) -> list[str]:
    errors = []
    name = None
    attributes = {}
    count = 0
    seen = []

    def finish() -> None:
        if name is None:
            return
        for key, expected in EXPECTED.items():
            if attributes.get(key) != expected:
                errors.append(f"{name}: {key} expected {expected!r}, got {attributes.get(key)!r}")

    for line in output.splitlines():
        if line.startswith("File: "):
            finish()
            name = line.removeprefix("File: ").strip()
            if not name.endswith(")") or "(" not in name:
                errors.append(f"invalid archive member heading: {name}")
            else:
                seen.append(name.rsplit("(", 1)[1][:-1])
            attributes = {}
            count += 1
            continue
        key, separator, value = line.strip().partition(":")
        if name is not None and separator and key in EXPECTED:
            if key in attributes:
                errors.append(f"{name}: duplicate {key}")
            attributes[key] = value.strip()
    finish()
    if count == 0:
        errors.append("archive attribute output has no members")
    if not members:
        errors.append("archive member list is empty")
    expected_counts = Counter(members)
    actual_counts = Counter(seen)
    for member in sorted(expected_counts.keys() | actual_counts.keys()):
        if expected_counts[member] != actual_counts[member]:
            errors.append(f"{member}: archive count {expected_counts[member]}, attribute count {actual_counts[member]}")
    return errors


def check_entity_capacity(preprocessor_output: str, endpoints: object) -> list[str]:
    """Compare selected middleware slots with the validated endpoint registry.

    Input is compiler preprocessor output (-dM), not an unprocessed header.
    This checks only entity counts; queue capacity and memory remain separate.
    """
    errors: list[str] = []
    requirements = {"RMW_UXRCE_MAX_SERVICES": 0, "RMW_UXRCE_MAX_PUBLISHERS": 0}
    if not isinstance(endpoints, list) or not endpoints:
        return ["endpoint registry: expected a nonempty list"]
    seen: set[str] = set()
    for endpoint in endpoints:
        if not isinstance(endpoint, dict) or not isinstance(endpoint.get("name"), str) or not endpoint["name"]:
            errors.append("endpoint registry: invalid name or entry")
            continue
        if endpoint["name"] in seen:
            errors.append(f"endpoint registry: duplicate {endpoint['name']}")
        seen.add(endpoint["name"])
        kind = endpoint.get("kind")
        if kind == "service":
            requirements["RMW_UXRCE_MAX_SERVICES"] += 1
        elif kind == "publisher":
            requirements["RMW_UXRCE_MAX_PUBLISHERS"] += 1
        else:
            errors.append(f"endpoint registry: invalid kind for {endpoint['name']}")
    for macro, needed in requirements.items():
        values = re.findall(r"^\s*#\s*define\s+" + re.escape(macro) + r"\s+(.*?)\s*$",
                            preprocessor_output, re.MULTILINE)
        if len(values) != 1 or not re.fullmatch(r"[0-9]+", values[0]):
            errors.append(f"{macro}: missing, duplicated or nonliteral effective capacity")
        elif int(values[0]) < needed:
            errors.append(f"{macro}: capacity {values[0]} is below {needed} endpoints")
    return errors


def main() -> int:
    capacity_mode = len(sys.argv) == 4 and sys.argv[1] == "--capacity"
    if not capacity_mode and len(sys.argv) != 3:
        print(json.dumps({"type": "error", "message": "usage: check_abi.py READELF_OUTPUT AR_MEMBER_LIST | --capacity MACROS REGISTRY"}))
        return 2
    try:
        if capacity_mode:
            macros = Path(sys.argv[2]).read_text(encoding="utf-8")
            endpoints = json.loads(Path(sys.argv[3]).read_text(encoding="utf-8"))
            errors = check_entity_capacity(macros, endpoints)
        else:
            output = Path(sys.argv[1]).read_text(encoding="utf-8")
            members = Path(sys.argv[2]).read_text(encoding="utf-8").splitlines()
            errors = check_archive_attributes(output, members)
    except (OSError, UnicodeError, ValueError) as exc:
        print(json.dumps({"type": "error", "message": str(exc)}))
        return 1
    print(json.dumps({"type": "result", "errors": errors}))
    return int(bool(errors))


if __name__ == "__main__":
    raise SystemExit(main())
