#!/usr/bin/env python3
"""Check bounds and local type references in draft ROS interface files.

This lightweight check supplements, but does not replace, rosidl generation or
serialized-size tests. Standard external message types need separate allocation
and size checks because their own definitions can contain unbounded fields.
"""

import json
from pathlib import Path
import re
import sys


TYPE = re.compile(r"^([A-Za-z][A-Za-z0-9_/]*)(?:<=([0-9]+))?(?:\[(<=\d+|\d*)\])?$")
PRIMITIVES = {"bool", "byte", "char", "float32", "float64", "int8", "uint8",
              "int16", "uint16", "int32", "uint32", "int64", "uint64", "string", "wstring"}
EXTERNAL_PACKAGES = {"builtin_interfaces", "sensor_msgs", "diagnostic_msgs"}


def check_interfaces(root: Path) -> list[str]:
    root = Path(root)
    errors = []
    messages = root / "msg"
    services = root / "srv"
    actions = root / "action"
    if not messages.is_dir() or not services.is_dir():
        return ["interface package must contain msg and srv directories"]
    local_types = {path.stem for path in messages.glob("*.msg")}
    for path in sorted([*messages.glob("*.msg"), *services.glob("*.srv"), *actions.glob("*.action")]):
        text = path.read_text(encoding="utf-8")
        separators = {".srv": 1, ".action": 2}.get(path.suffix)
        if separators is not None and sum(line.strip() == "---" for line in text.splitlines()) != separators:
            errors.append(f"{path}: expected {separators} section separator(s)")
        for number, line in enumerate(text.splitlines(), 1):
            line = line.split("#", 1)[0].strip()
            if not line or line == "---":
                continue
            parts = line.split(maxsplit=1)
            if len(parts) != 2:
                errors.append(f"{path}:{number}: invalid field declaration")
                continue
            type_name, field = parts
            if "=" in field:
                continue
            match = TYPE.fullmatch(type_name)
            if not match:
                errors.append(f"{path}:{number}: invalid type {type_name}")
                continue
            base, string_bound, array_bound = match.groups()
            if string_bound is not None and base not in {"string", "wstring"}:
                errors.append(f"{path}:{number}: string bound on non-string type {type_name}")
            if base in {"string", "wstring"} and (not string_bound or int(string_bound) == 0):
                errors.append(f"{path}:{number}: unbounded string {field}")
            if array_bound is not None and (not array_bound or int(array_bound.removeprefix("<=")) == 0):
                errors.append(f"{path}:{number}: unbounded sequence {field}")
            if "/" in base:
                package, name = base.split("/", 1)
                if package == "smoothie_interfaces" and name not in local_types:
                    errors.append(f"{path}:{number}: missing local type {base}")
                elif package != "smoothie_interfaces" and package not in EXTERNAL_PACKAGES:
                    errors.append(f"{path}:{number}: unknown external package {package}")
            elif base not in PRIMITIVES and base not in local_types:
                errors.append(f"{path}:{number}: missing local type {base}")
    return errors


def main() -> int:
    if len(sys.argv) != 2:
        print(json.dumps({"type": "error", "message": "usage: check_contract.py PACKAGE_ROOT"}))
        return 2
    try:
        errors = check_interfaces(Path(sys.argv[1]))
    except (OSError, UnicodeError) as exc:
        print(json.dumps({"type": "error", "message": str(exc)}))
        return 1
    print(json.dumps({"type": "result", "errors": errors}))
    return int(bool(errors))


if __name__ == "__main__":
    raise SystemExit(main())
