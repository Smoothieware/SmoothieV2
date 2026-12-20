"""RAM gate on the MICROROS=1 firmware link map.

Fails when generated ROS metadata that the firmware never reads takes RAM
again: type descriptions (rosidl_generator_c `__description.c`), the
introspection tables and the rosidl_typesupport_c dispatcher. The 33-byte
type hashes (`.data.hash.N` in the description objects) stay: rcl copies one
per endpoint type, so they are reported as type_hash_bytes, not refused. With
--max-bytes it also caps the static RAM of libmicroros.a plus the micro-ROS
module objects, and --max-region NAME=BYTES caps one region (axi, dtcm,
sram_1); the result reports the bytes per region. --max-group caps the
library's .data (lib_data) or other RAM (lib_bss), or the job path tables
(job_tables).

Output: JSONL on stdout (`result` or `error`), exit status 0 or 1.
"""
import argparse
import json
import re
import sys
from pathlib import Path

RAM_SECTIONS = {".data", ".bss", ".sram_1_bss", ".dtcm_bss"}
FORBIDDEN = {
    "type_description": re.compile(r"__description\.c\.obj\)"),
    "introspection": re.compile(r"__rosidl_typesupport_introspection_c-"),
    "typesupport_dispatcher": re.compile(r"__rosidl_typesupport_c-"),
}
TYPE_HASH = re.compile(r"^\.data\.hash\.\d+$")
JOB_TABLE = re.compile(r"job_inventoryE$|job_listE$")
OUTPUT = re.compile(r"^(\.[\w.]+)\b")
FULL = re.compile(r"^ (\S+)\s+0x([0-9a-f]+)\s+0x([0-9a-f]+)\s+(\S.*)$")
NAME_ONLY = re.compile(r"^ (\S+)$")
CONTINUED = re.compile(r"^\s+0x([0-9a-f]+)\s+0x([0-9a-f]+)\s+(\S.*)$")


def ram_inputs(lines):
    """Yield (output section, input section, size, object) for RAM sections."""
    output, pending = None, None
    for line in lines:
        line = line.rstrip("\n")
        match = OUTPUT.match(line)
        if match:
            output, pending = match.group(1), None
            continue
        if output not in RAM_SECTIONS:
            continue
        match = FULL.match(line)
        if match:
            pending = None
            yield output, match.group(1), int(match.group(3), 16), match.group(4)
            continue
        match = NAME_ONLY.match(line)
        if match:
            pending = match.group(1)
            continue
        match = CONTINUED.match(line)
        if match and pending:
            yield output, pending, int(match.group(2), 16), match.group(3)
            pending = None


def micro_ros(obj):
    return "libmicroros.a(" in obj or "/modules/utils/microros/" in obj


REGION = {".data": "axi", ".bss": "axi", ".dtcm_bss": "dtcm", ".sram_1_bss": "sram_1"}


def check(lines, max_bytes=None, max_regions=None, max_groups=None):
    forbidden = {name: 0 for name in FORBIDDEN}
    total = hashes = 0
    groups = {"lib_data": 0, "lib_bss": 0, "job_tables": 0}
    regions = {"axi": 0, "dtcm": 0, "sram_1": 0}
    for output, section, size, obj in ram_inputs(lines):
        if not size or not micro_ros(obj):
            continue
        total += size
        regions[REGION[output]] += size
        if "libmicroros.a(" in obj:
            groups["lib_data" if output == ".data" else "lib_bss"] += size
        elif JOB_TABLE.search(section):
            groups["job_tables"] += size
        if FORBIDDEN["type_description"].search(obj) and TYPE_HASH.match(section):
            hashes += size
            continue
        for name, pattern in FORBIDDEN.items():
            if pattern.search(obj):
                forbidden[name] += size
    errors = [f"{name} takes {size} bytes of RAM" for name, size in forbidden.items() if size]
    if max_bytes is not None and total > max_bytes:
        errors.append(f"micro-ROS static RAM {total} exceeds budget {max_bytes}")
    for name, limit in (max_regions or {}).items():
        if name not in regions:
            errors.append(f"unknown region {name}")
        elif regions[name] > limit:
            errors.append(f"micro-ROS static RAM in {name} {regions[name]} exceeds budget {limit}")
    for name, limit in (max_groups or {}).items():
        if name not in groups:
            errors.append(f"unknown group {name}")
        elif name == "job_tables" and not groups[name]:
            errors.append("job_tables matched nothing: update JOB_TABLE")
        elif groups[name] > limit:
            errors.append(f"micro-ROS static RAM of {name} {groups[name]} exceeds budget {limit}")
    return {"groups": groups, "micro_ros_ram_bytes": total, "regions": regions, "type_hash_bytes": hashes, "forbidden_bytes": forbidden, "errors": errors}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", type=Path)
    parser.add_argument("--max-bytes", type=int)
    parser.add_argument("--max-region", action="append", default=[], metavar="NAME=BYTES",
                        help="cap of one region: axi, dtcm or sram_1 (repeatable)")
    parser.add_argument("--max-group", action="append", default=[], metavar="NAME=BYTES",
                        help="cap of lib_data, lib_bss or job_tables (repeatable)")
    args = parser.parse_args(argv)
    try:
        caps = {k: int(v) for k, v in (item.split("=", 1) for item in args.max_region)}
        group_caps = {k: int(v) for k, v in (item.split("=", 1) for item in args.max_group)}
    except ValueError:
        print(json.dumps({"type": "error", "message": "--max-region and --max-group need NAME=BYTES"}))
        return 1
    try:
        with args.map.open(errors="replace") as lines:
            result = check(lines, args.max_bytes, caps, group_caps)
    except OSError as error:
        print(json.dumps({"type": "error", "message": str(error)}))
        return 1
    if result["errors"]:
        print(json.dumps({"type": "error", "map": str(args.map), **result}))
        return 1
    print(json.dumps({"type": "result", "check": "ram_map", "map": str(args.map), "status": "passed", **result}))
    return 0


if __name__ == "__main__":
    sys.exit(main())
