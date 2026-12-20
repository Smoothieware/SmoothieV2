#!/usr/bin/env python3
"""Build an unqualified endpoint manifest from declared names and schemas."""

import hashlib
import json
from pathlib import Path
import re
import sys

from check_contract import PRIMITIVES, TYPE as FIELD_TYPE


NAME = re.compile(r"[a-z][a-z0-9_]*(?:/[a-z][a-z0-9_]*)*\Z")
TYPE = re.compile(r"([a-z][a-z0-9_]*)/(msg|srv)/([A-Z][A-Za-z0-9]*)\Z")
STANDARD_TYPES = {"sensor_msgs/msg/JointState", "diagnostic_msgs/msg/DiagnosticArray"}
# Transport budgets for the candidate 1024-byte UDP profile (input history 2,
# output history 16; 12 is rejected by rmw_microxrcedds, which needs a power of two). Best effort: one flushed sample of 1000 serialized bytes
# fits one packet (reserve/send check 540cda604c9d42b398e086175e58434f).
# Reliable: 960 payload bytes per fragment, below the 974 observed when a
# 13,633-byte reply crossed 14 packets (d43a3e9361e44c779824a073390147b3).
BEST_EFFORT_BUDGET = 1000
RELIABLE_FRAGMENT_BYTES = 960
RELIABLE_REQUEST_BUDGET = 2 * RELIABLE_FRAGMENT_BYTES
RELIABLE_REPLY_BUDGET = 16 * RELIABLE_FRAGMENT_BYTES
PAGED_ENTRIES = re.compile(r"([A-Z][A-Za-z0-9]*)\[<=([0-9]+)\]\s+entries\Z")
SERVICE_TYPES = {
    "info": "GetInfo", "capabilities": "ListResources", "requests/get": "GetRequest",
    "operations/get": "GetOperation", "config/get": "GetSetting", "jobs/list": "ListJobs",
    "control": "Control", "lifecycle": "SetLifecycle", "faults/control": "FaultControl",
    "motion/move": "Move", "motion/home": "Home", "motion/control": "MotionControl",
    "motors/control": "MotorControl", "heaters/control": "HeaterControl", "probe/run": "Probe",
    "bed_level/run": "Level", "outputs/control": "OutputControl", "gpio": "Gpio",
    "extruders/control": "ExtruderControl", "tools/control": "ToolControl", "cycles/run": "RunCycle",
    "jobs/control": "JobControl", "config/set": "SetSetting", "config/save": "SaveSettings",
    "gcode/send": "SendGcode", "operations/cancel": "CancelOperation",
}
PUBLISHER_TYPES = {
    "state": "smoothie_interfaces/msg/MachineState", "motion/state": "smoothie_interfaces/msg/MotionState",
    "joint_states": "sensor_msgs/msg/JointState", "joint_quality": "smoothie_interfaces/msg/JointQuality",
    "motors/state": "smoothie_interfaces/msg/MotorStateArray",
    "temperatures/state": "smoothie_interfaces/msg/TemperatureStateArray",
    "inputs/state": "smoothie_interfaces/msg/InputStateArray", "outputs/state": "smoothie_interfaces/msg/OutputStateArray",
    "tools/state": "smoothie_interfaces/msg/ToolStateArray", "voltage/state": "smoothie_interfaces/msg/VoltageStateArray",
    "jobs/state": "smoothie_interfaces/msg/JobState", "operations/events": "smoothie_interfaces/msg/OperationEvent",
    "diagnostics": "diagnostic_msgs/msg/DiagnosticArray",
}
READ_SERVICES = {"info", "capabilities", "requests/get", "operations/get", "config/get", "jobs/list"}
HOST_ACTIONS = {
    "motion/move_action": "Move", "motion/home_action": "Home",
    "heaters/wait_action": "HeaterWait", "heaters/autotune_action": "HeaterAutotune",
    "probe/run_action": "Probe", "bed_level/run_action": "Level",
    "jobs/run_action": "RunJob", "tools/select_action": "SelectTool",
}
# Rate is periodic Hz; None denotes transition-driven or request/reply.
TOPIC_PROFILES = {
    "state": ("reliable", 1, 1), "motion/state": ("best_effort", 1, 20),
    "joint_states": ("best_effort", 1, 20), "joint_quality": ("best_effort", 1, 20),
    "motors/state": ("best_effort", 1, 10), "temperatures/state": ("best_effort", 1, 5),
    "inputs/state": ("best_effort", 1, 10), "outputs/state": ("best_effort", 1, 10),
    "tools/state": ("best_effort", 1, 10), "voltage/state": ("best_effort", 1, 5),
    "jobs/state": ("reliable", 1, 2), "operations/events": ("reliable", 8, None),
    "diagnostics": ("reliable", 1, 1),
}


def local_schema_closure(path: Path, package_root: Path) -> tuple[str, list[str]]:
    """Hash reachable local definitions; identify external types left unresolved."""
    pending = [(path, False)]
    files = {}
    external = set()
    active = set()
    while pending:
        current, leaving = pending.pop()
        relative = current.relative_to(package_root).as_posix()
        if leaving:
            active.remove(relative)
            continue
        if relative in active:
            raise ValueError(f"cyclic schema dependency at {relative}")
        if relative in files:
            continue
        if not current.is_file():
            raise ValueError(f"missing nested schema {relative}")
        data = current.read_bytes()
        files[relative] = hashlib.sha256(data).hexdigest()
        active.add(relative)
        pending.append((current, True))
        for line in data.decode("utf-8").splitlines():
            line = line.split("#", 1)[0].strip()
            if not line or line == "---":
                continue
            parts = line.split(maxsplit=1)
            if len(parts) != 2:
                raise ValueError(f"invalid schema declaration in {relative}")
            if "=" in parts[1]:
                continue
            match = FIELD_TYPE.fullmatch(parts[0])
            if not match:
                raise ValueError(f"invalid field type in {relative}: {parts[0]}")
            base = match.group(1)
            if base in PRIMITIVES:
                continue
            if "/" in base:
                package, name = base.split("/", 1)
                if package != "smoothie_interfaces":
                    external.add(base)
                    continue
            else:
                name = base
            pending.append((package_root / "msg" / f"{name}.msg", False))
    encoded = json.dumps(sorted(files.items()), separators=(",", ":")).encode("utf-8")
    return hashlib.sha256(encoded).hexdigest(), sorted(external)


def complete_schema_closure(package: str, category: str, name: str,
                            roots: dict[str, Path]) -> tuple[str | None, list[str]]:
    """Hash actual reachable message files, or report every missing external type."""
    files: dict[str, str] = {}
    active: set[str] = set()
    unresolved: set[str] = set()
    pending = [(package, category, name, False)]
    while pending:
        pkg, kind, typename, leaving = pending.pop()
        key = f"{pkg}/{kind}/{typename}"
        if leaving:
            active.remove(key)
            continue
        if key in active:
            raise ValueError(f"cyclic schema dependency at {key}")
        if key in files:
            continue
        root = roots.get(pkg)
        path = Path(root) / kind / f"{typename}.{kind}" if root is not None else None
        if path is None or not path.is_file():
            if pkg == "smoothie_interfaces":
                raise ValueError(f"missing nested schema {key}")
            unresolved.add(f"{pkg}/{typename}")
            continue
        data = path.read_bytes()
        files[key] = hashlib.sha256(data).hexdigest()
        active.add(key)
        pending.append((pkg, kind, typename, True))
        for line in data.decode("utf-8").splitlines():
            line = line.split("#", 1)[0].strip()
            if not line or line == "---":
                continue
            parts = line.split(maxsplit=1)
            if len(parts) != 2:
                raise ValueError(f"invalid schema declaration in {key}")
            if "=" in parts[1]:
                continue
            match = FIELD_TYPE.fullmatch(parts[0])
            if not match:
                raise ValueError(f"invalid field type in {key}: {parts[0]}")
            base = match.group(1)
            if base in PRIMITIVES:
                continue
            segments = base.split("/")
            if len(segments) == 1:
                child_pkg, child_name = pkg, segments[0]
            elif len(segments) == 2:
                child_pkg, child_name = segments
            elif len(segments) == 3 and segments[1] == "msg":
                child_pkg, _, child_name = segments
            else:
                raise ValueError(f"invalid message reference {base} in {key}")
            pending.append((child_pkg, "msg", child_name, False))
    if unresolved:
        return None, sorted(unresolved)
    encoded = json.dumps(sorted(files.items()), separators=(",", ":")).encode("utf-8")
    return hashlib.sha256(encoded).hexdigest(), []


def validate_profile(registry: list[dict]) -> list[str]:
    expected = {name: ("service", f"smoothie_interfaces/srv/{type_name}")
                for name, type_name in SERVICE_TYPES.items()}
    expected.update({name: ("publisher", type_name) for name, type_name in PUBLISHER_TYPES.items()})
    actual = {item.get("name"): (item.get("kind"), item.get("type"))
              for item in registry if isinstance(item, dict)}
    errors = [f"missing endpoint {name}" for name in sorted(expected.keys() - actual.keys())]
    errors += [f"unexpected endpoint {name}" for name in sorted(actual.keys() - expected.keys())]
    errors += [f"endpoint {name} has wrong kind or type" for name in sorted(expected.keys() & actual.keys())
               if expected[name] != actual[name]]
    for item in registry:
        if not isinstance(item, dict) or item.get("name") not in expected:
            continue
        name = item["name"]
        access = ("observe" if name in PUBLISHER_TYPES else "read" if name in READ_SERVICES
                  else "mixed" if name == "gpio" else "mutate")
        if item.get("access") != access:
            errors.append(f"endpoint {name} has wrong access")
        qos, depth, rate = TOPIC_PROFILES.get(name, ("reliable", None, None))
        for field, value in (("qos", qos), ("durability", "volatile"),
                             ("depth", depth), ("rate_hz", rate)):
            actual_value = item.get(field)
            if field not in item or actual_value != value or isinstance(actual_value, bool):
                errors.append(f"endpoint {name} has wrong {field}")
    return errors


def build_action_manifest(package_root: Path, external_roots: dict[str, Path] | None = None) -> list[dict]:
    """Identify the host actions and their source dependencies, not ROS wire hashes."""
    package_root = Path(package_root)
    expected = set(HOST_ACTIONS.values())
    actual = {path.stem for path in (package_root / "action").glob("*.action")}
    if actual != expected:
        raise ValueError(f"host action types differ: missing {sorted(expected - actual)}, "
                         f"unexpected {sorted(actual - expected)}")
    roots = {**(external_roots or {}), "smoothie_interfaces": package_root}
    entries = []
    for name, typename in sorted(HOST_ACTIONS.items()):
        path = package_root / "action" / f"{typename}.action"
        digest, unresolved = complete_schema_closure("smoothie_interfaces", "action", typename, roots)
        entries.append({"name": name, "type": f"smoothie_interfaces/action/{typename}",
                        "schema_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                        "schema_closure_sha256": digest,
                        "unresolved_external_types": unresolved})
    return entries


def paging(path: Path) -> tuple[str, int] | None:
    """Return (element, capacity) for a page_index/page_count/entries schema."""
    fields = [line.split("#", 1)[0].strip() for line in path.read_text().splitlines()]
    names = {f.split()[1] for f in fields if len(f.split()) == 2}
    if not {"page_index", "page_count"} <= names:
        return None
    for field in fields:
        match = PAGED_ENTRIES.fullmatch(field)
        if match:
            return match.group(1), int(match.group(2))
    raise ValueError(f"{path.name}: page fields without a bounded entries sequence")


def apply_sizes(entry: dict, path: Path | None, sizes: dict[str, int]) -> None:
    """Fill measured maxima and enforce the transport budgets for one endpoint."""
    base = entry["type"].rsplit("/", 1)[1]
    def size(key):
        value = sizes.get(key)
        if not isinstance(value, int) or value <= 0:
            raise ValueError(f"{entry['name']}: no measured codec size for {key}")
        return value
    name = entry["name"]
    if entry["kind"] == "service":
        request, response = size(base + "_Request"), size(base + "_Response")
        if request > RELIABLE_REQUEST_BUDGET:
            raise ValueError(f"{name}: request {request} exceeds reliable input budget {RELIABLE_REQUEST_BUDGET}")
        if response > RELIABLE_REPLY_BUDGET:
            raise ValueError(f"{name}: response {response} exceeds reliable output budget {RELIABLE_REPLY_BUDGET}")
        entry.update(max_request_bytes=request, max_response_bytes=response,
                     max_serialized_bytes=max(request, response))
        return
    total = size(base)
    entry["max_serialized_bytes"] = total
    if entry["qos"] == "reliable":
        if total > RELIABLE_REPLY_BUDGET:
            raise ValueError(f"{name}: sample {total} exceeds reliable output budget {RELIABLE_REPLY_BUDGET}")
        return
    if total <= BEST_EFFORT_BUDGET:
        return
    paged = paging(path) if path is not None else None
    if paged is None:
        raise ValueError(f"{name}: best-effort sample {total} exceeds budget {BEST_EFFORT_BUDGET} and is not paged")
    element, capacity = paged
    single = total - (capacity - 1) * size(element)
    if single > BEST_EFFORT_BUDGET:
        raise ValueError(f"{name}: single entry page {single} exceeds best-effort budget {BEST_EFFORT_BUDGET}")
    entry["paging"] = {"element": element, "capacity": capacity, "max_single_entry_page_bytes": single}


def build_manifest(registry: list[dict], package_root: Path,
                   external_roots: dict[str, Path] | None = None,
                   codec_sizes: dict[str, int] | None = None) -> dict:
    if not isinstance(registry, list) or not registry:
        raise ValueError("endpoint registry must be a nonempty list")
    seen = set()
    entries = []
    for item in registry:
        if not isinstance(item, dict):
            raise ValueError("endpoint entry must be an object")
        name = item.get("name")
        if not isinstance(name, str) or not NAME.fullmatch(name):
            raise ValueError(f"invalid endpoint name {name!r}")
        if name in seen:
            raise ValueError(f"duplicate endpoint name {name}")
        seen.add(name)
        kind, type_name = item.get("kind"), item.get("type")
        if kind not in {"service", "publisher"} or not isinstance(type_name, str):
            raise ValueError(f"{name}: invalid endpoint kind or type")
        match = TYPE.fullmatch(type_name)
        if not match or match.group(2) != ("srv" if kind == "service" else "msg"):
            raise ValueError(f"{name}: invalid endpoint type {type_name}")
        package, category, base = match.groups()
        digest = None
        closure_digest = None
        external = []
        if package == "smoothie_interfaces":
            path = Path(package_root) / category / f"{base}.{category}"
            if not path.is_file():
                raise ValueError(f"{name}: missing schema {type_name}")
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            closure_digest, external = local_schema_closure(path, Path(package_root))
        elif type_name not in STANDARD_TYPES:
            raise ValueError(f"{name}: unsupported external type {type_name}")
        else:
            external = [type_name]
        if item.get("access") not in {"read", "mutate", "mixed", "observe"}:
            raise ValueError(f"{name}: invalid access")
        if item.get("qos") not in {"reliable", "best_effort"}:
            raise ValueError(f"{name}: invalid QoS")
        entry = {**item, "schema_sha256": digest, "local_schema_closure_sha256": closure_digest,
                 "unresolved_external_types": external, "max_serialized_bytes": None}
        if external_roots is not None:
            roots = {**external_roots, "smoothie_interfaces": Path(package_root)}
            entry["schema_closure_sha256"], entry["unresolved_external_types"] = \
                complete_schema_closure(package, category, base, roots)
        if codec_sizes is not None:
            apply_sizes(entry, Path(package_root) / category / f"{base}.{category}"
                        if package == "smoothie_interfaces" else None, codec_sizes)
        entries.append(entry)
    # Frozen only with measured sizes for every endpoint and a fully resolved closure.
    qualified = (codec_sizes is not None and external_roots is not None and
                 all(not entry["unresolved_external_types"] for entry in entries))
    result = {"schema": 1, "qualified": qualified, "endpoints": sorted(entries, key=lambda entry: entry["name"])}
    if codec_sizes is not None:
        result["budgets"] = {"best_effort": BEST_EFFORT_BUDGET, "reliable_request": RELIABLE_REQUEST_BUDGET,
                             "reliable_reply": RELIABLE_REPLY_BUDGET}
    return result


def load_codec_sizes(path: Path) -> dict[str, int]:
    """Read maximum_fixture_bytes per message type from codec-check JSONL output."""
    sizes: dict[str, int] = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        try:
            record = json.loads(line)
        except ValueError:
            continue
        if not isinstance(record, dict) or record.get("type") != "result" or "maximum_fixture_bytes" not in record:
            continue
        name, value = record.get("message_type"), record.get("maximum_fixture_bytes")
        if not isinstance(name, str) or not isinstance(value, int):
            raise ValueError(f"invalid codec size record {record!r}")
        if sizes.setdefault(name, value) != value:
            raise ValueError(f"conflicting codec sizes for {name}")
    if not sizes:
        raise ValueError("codec size file has no result records")
    return sizes


USAGE = "usage: endpoint_manifest.py REGISTRY PACKAGE_ROOT [--external-roots ROOTS_JSON] [--codec-sizes JSONL]"


def main() -> int:
    args = sys.argv[1:]
    options = {}
    if len(args) < 2 or len(args) % 2:
        print(json.dumps({"type": "error", "message": USAGE}))
        return 2
    for flag, value in zip(args[2::2], args[3::2]):
        if flag not in ("--external-roots", "--codec-sizes") or flag in options:
            print(json.dumps({"type": "error", "message": USAGE}))
            return 2
        options[flag] = value
    try:
        registry = json.loads(Path(args[0]).read_text(encoding="utf-8"))
        roots = None
        if "--external-roots" in options:
            roots = json.loads(Path(options["--external-roots"]).read_text(encoding="utf-8"))
            if not isinstance(roots, dict) or any(
                not isinstance(key, str) or not re.fullmatch(r"[a-z][a-z0-9_]*", key) or
                not isinstance(value, str) or not value for key, value in roots.items()
            ):
                raise ValueError("external roots must map package names to directory paths")
        sizes = load_codec_sizes(Path(options["--codec-sizes"])) if "--codec-sizes" in options else None
        manifest = build_manifest(registry, Path(args[1]), external_roots=roots, codec_sizes=sizes)
        manifest["host_actions"] = build_action_manifest(Path(args[1]), roots)
        profile_errors = validate_profile(registry)
        if profile_errors:
            raise ValueError("; ".join(profile_errors))
    except (OSError, UnicodeError, ValueError) as exc:
        print(json.dumps({"type": "error", "message": str(exc)}))
        return 1
    print(json.dumps({"type": "result", **manifest}, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
