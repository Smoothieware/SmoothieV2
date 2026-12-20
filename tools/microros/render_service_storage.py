#!/usr/bin/env python3
"""Render typed, non-owning bounded service and publisher message storage from actual schemas.

Generated storage belongs to one ROS task. Bind before use and keep its address
stable until every consumer releases it. Never call generated __fini functions
on these borrowed arrays and strings. This tool supplies no handlers/executor
and makes no firmware RAM-fit claim. Only the manifest's MCU services are used.
"""
import argparse
import json
from pathlib import Path
import re

from check_contract import TYPE, PRIMITIVES
from endpoint_manifest import PUBLISHER_TYPES, SERVICE_TYPES

# Standard types reached from the publishers, with the bounds of the codec
# profile (integration/standard_fixture_profile.json) on their unbounded
# fields. JointState velocity/effort are capped at 0 there: they get one slot
# here (a sequence cannot be empty) and the publisher keeps their size at 0.
EXTERNAL = {
    "builtin_interfaces/Time": "int32 sec\nuint32 nanosec",
    "std_msgs/Header": "builtin_interfaces/Time stamp\nstring<=32 frame_id",
    "sensor_msgs/Temperature": "std_msgs/Header header\nfloat64 temperature\nfloat64 variance",
    "sensor_msgs/JointState": "std_msgs/Header header\nstring<=32[<=6] name\nfloat64[<=6] position\n"
                              "float64[<=1] velocity\nfloat64[<=1] effort",
    # Diagnostics: four entries of at most four values (RosTopicPublisher).
    "diagnostic_msgs/DiagnosticArray": "std_msgs/Header header\ndiagnostic_msgs/DiagnosticStatus[<=4] status",
    "diagnostic_msgs/DiagnosticStatus": "byte level\nstring<=32 name\nstring<=32 message\n"
                                        "string<=16 hardware_id\ndiagnostic_msgs/KeyValue[<=4] values",
    "diagnostic_msgs/KeyValue": "string<=24 key\nstring<=24 value",
}


def snake(name):
    return re.sub(r"([a-z0-9])([A-Z])", r"\1_\2",
                  re.sub(r"([A-Z]+)([A-Z][a-z])", r"\1_\2", name)).lower()


def declarations(text):
    result = []
    for line in text.splitlines():
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        parts = line.split()
        if len(parts) != 2:
            raise ValueError("unsupported field declaration: " + line)
        kind, name = parts
        if "=" in name:
            continue
        match = TYPE.fullmatch(kind)
        if not match or not re.fullmatch(r"[a-z][a-z0-9_]*", name):
            raise ValueError("invalid field declaration: " + line)
        base, bound, array = match.groups()
        if base == "wstring":
            raise ValueError("unsupported wide string: " + name)
        if base == "string" and (bound is None or int(bound) == 0):
            raise ValueError("unbounded string: " + name)
        if bound is not None and base != "string":
            raise ValueError("string bound on non-string: " + name)
        if array == "" or (array is not None and int(array.removeprefix("<=")) == 0):
            raise ValueError("unbounded or empty sequence: " + name)
        result.append((base, int(bound) if bound else None, array, name))
    return result


def render(package, destination):
    if destination.exists():
        raise ValueError("refusing to overwrite existing service storage")
    definitions, includes, active = {}, set(), set()
    roots = []
    for service in SERVICE_TYPES.values():
        source = package / "srv" / (service + ".srv")
        parts = source.read_text().split("---")
        if len(parts) != 2:
            raise ValueError("invalid service sections: " + service)
        includes.add(f"smoothie_interfaces/srv/detail/{snake(service)}__struct.h")
        for suffix, text in zip(("Request", "Response"), parts):
            key = "smoothie_interfaces__srv__" + service + "_" + suffix
            roots.append(key)
            definitions[key] = declarations(text)

    ordered = []
    publisher_roots = []

    def child_key(base):
        parts = base.split("/")
        if len(parts) == 3 and parts[1] == "msg":
            parts = [parts[0], parts[2]]
        if len(parts) == 2 and "/".join(parts) in EXTERNAL:
            key = parts[0] + "__msg__" + parts[1]
            if key not in definitions:
                definitions[key] = declarations(EXTERNAL["/".join(parts)])
                includes.add(f"{parts[0]}/msg/detail/{snake(parts[1])}__struct.h")
            return key
        if len(parts) == 1:
            name = parts[0]
        elif len(parts) == 2 and parts[0] == "smoothie_interfaces":
            name = parts[1]
        elif len(parts) == 3 and parts[:2] == ["smoothie_interfaces", "msg"]:
            name = parts[2]
        else:
            raise ValueError("unsupported service storage dependency: " + base)
        if not re.fullmatch(r"[A-Z][A-Za-z0-9]*", name):
            raise ValueError("invalid message name: " + base)
        key = "smoothie_interfaces__msg__" + name
        if key not in definitions:
            definitions[key] = declarations((package / "msg" / (name + ".msg")).read_text())
            includes.add(f"smoothie_interfaces/msg/detail/{snake(name)}__struct.h")
        return key

    def visit(key):
        if key in active:
            raise ValueError("recursive service storage: " + key)
        if key in ordered:
            return
        active.add(key)
        for base, _, _, _ in definitions[key]:
            if base not in PRIMITIVES:
                visit(child_key(base))
        active.remove(key)
        ordered.append(key)

    for kind in sorted(set(PUBLISHER_TYPES.values())):
        key = child_key(kind)
        if key not in publisher_roots:
            publisher_roots.append(key)
    for key in roots + publisher_roots:
        visit(key)
    lines = ["// Generated from bounded service schemas; do not call __fini on borrowed storage.",
             "#pragma once", "#include <cstddef>"]
    lines += [f"#include <{path}>" for path in sorted(includes)]
    for key in ordered:
        members, binding = [], ["        value = {};"]
        validation = ["        (void)value;"]
        for base, bound, array, name in definitions[key]:
            sequence = array is not None and array.startswith("<=")
            count = int(array.removeprefix("<=")) if array is not None else None
            suffix = f"[{count}]" if count is not None else ""
            expression = "value." + name
            child = child_key(base) if base not in PRIMITIVES else None
            if sequence:
                validation.append(
                    f"        if({expression}.data != {name}_data || "
                    f"{expression}.capacity != {count} || {expression}.size > {count}) return false;")
                # The generated field itself is the authoritative element type.
                members.append(f"    using {name}_element = decltype({key}{{}}.{name}.data[0]);")
                members.append(f"    typename std::remove_reference<{name}_element>::type {name}_data[{count}];")
                binding += [f"        {expression}.data = {name}_data;",
                            f"        {expression}.capacity = {count};"]
            if base == "string":
                members.append(f"    char {name}_text{suffix}[{bound + 1}];")
            elif child:
                members.append(f"    Backing_{child} {name}_backing{suffix};")
            if count is not None:
                binding.append(f"        for(size_t i = 0; i < {count}; ++i) {{")
                target = expression + (".data[i]" if sequence else "[i]")
                index, indent = "[i]", "            "
            else:
                target, index, indent = expression, "", "        "
            if base == "string":
                binding += [f"{indent}{target}.data = {name}_text{index};",
                            f"{indent}{target}.capacity = {bound + 1};",
                            f"{indent}{target}.size = 0;",
                            f"{indent}{name}_text{index}[0] = '\\0';"]
            elif child:
                binding.append(f"{indent}{name}_backing{index}.bind({target});")
            if count is not None:
                binding.append("        }")
            if base == "string" or child:
                if count is not None:
                    limit = expression + ".size" if sequence else str(count)
                    validation.append(f"        for(size_t i = 0; i < {limit}; ++i) {{")
                if base == "string":
                    # Test identity and bounds before reading any borrowed byte.
                    # The pinned serializer scans text rather than trusting size.
                    validation += [
                        f"{indent}if({target}.data != {name}_text{index} || "
                        f"{target}.capacity != {bound + 1} || {target}.size > {bound}) return false;",
                        f"{indent}if({target}.data[{target}.size] != '\\0' || "
                        f"std::memchr({target}.data, '\\0', {target}.size) != nullptr) return false;"]
                else:
                    validation.append(f"{indent}if(!{name}_backing{index}.valid({target})) return false;")
                if count is not None:
                    validation.append("        }")
        lines += [f"struct Backing_{key} {{", *members,
                  f"    void bind({key} &value) noexcept {{", *binding, "    }",
                  f"    bool valid(const {key} &value) const noexcept {{", *validation,
                  "        return true;", "    }", "};"]
    # The session chooses lifetimes/reuse. Do not instantiate all large replies
    # or overlay active executor requests just because every type is available.
    for key in roots + publisher_roots:
        lines += [f"struct Storage_{key} {{", f"    {key} value;", f"    Backing_{key} backing;",
                  f"    Storage_{key}() = default;",
                  f"    Storage_{key}(const Storage_{key} &) = delete;",
                  f"    Storage_{key} &operator=(const Storage_{key} &) = delete;",
                  "    void bind() noexcept { backing.bind(value); }",
                  "    bool valid() const noexcept { return backing.valid(value); }", "};"]
    lines.insert(3, "#include <type_traits>")
    lines.insert(3, "#include <cstring>")
    with destination.open("x") as output:
        output.write("\n".join(lines) + "\n")
    return {"services": len(SERVICE_TYPES), "messages": len(roots), "publishers": len(publisher_roots),
            "reachable_types": len(ordered)}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--package", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    try:
        print(json.dumps({"type": "artifact", "path": str(args.output),
                          "storage": render(args.package, args.output)}))
    except (OSError, ValueError) as error:
        print(json.dumps({"type": "error", "message": str(error)}))
        raise SystemExit(1)
