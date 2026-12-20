"""Render the typed entity table from the canonical endpoint inventory.

The table creates no executor, message buffers or handlers. Graph creation
alone does not qualify endpoint behavior or firmware memory fit.
"""
import argparse
import json
import re
from pathlib import Path
from endpoint_manifest import SERVICE_TYPES, PUBLISHER_TYPES, TOPIC_PROFILES


def render(destination: Path):
    if destination.exists():
        raise ValueError("refusing to overwrite an existing entity table")
    # Handles come straight from the micro-ROS typesupport: the
    # rosidl_typesupport_c dispatcher would link the introspection tables.
    includes = ["#include <rcl/service.h>", "#include <rcl/publisher.h>",
                "#include <rosidl_runtime_c/service_type_support_struct.h>"]
    publishers, services = [], []
    for name, typename in PUBLISHER_TYPES.items():
        package, kind, short = typename.split("/")
        stem = re.sub(r"(?<!^)(?=[A-Z])", "_", short).lower()
        includes.append(f"#include <{package}/{kind}/{stem}.h>")
        includes.append(f"#include <{package}/{kind}/detail/{stem}__rosidl_typesupport_microxrcedds_c.h>")
        reliability, depth, _ = TOPIC_PROFILES[name]
        publishers.append((name, package, short, reliability, depth))
    for name, short in SERVICE_TYPES.items():
        stem = re.sub(r"(?<!^)(?=[A-Z])", "_", short).lower()
        includes.append(f"#include <smoothie_interfaces/srv/{stem}.h>")
        services.append((name, short))
    # The generated headers declare message handles only.
    lines = includes + ['extern "C" {']
    for _, short in services:
        lines.append("const rosidl_service_type_support_t *ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME("
                     f"rosidl_typesupport_microxrcedds_c, smoothie_interfaces, srv, {short})();")
    lines += ["}", "static const PublisherDefinition publisher_definitions[] = {"]
    for name, package, short, reliability, depth in publishers:
        policy = "BEST_EFFORT" if reliability == "best_effort" else "RELIABLE"
        lines.append(f'    {{"{name}", ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_microxrcedds_c, {package}, msg, {short}), '
                     f'RMW_QOS_POLICY_RELIABILITY_{policy}, {depth}}},')
    lines += ["};", "static const ServiceDefinition service_definitions[] = {"]
    for name, short in services:
        lines.append(f'    {{"{name}", ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_microxrcedds_c, smoothie_interfaces, srv, {short})}},')
    lines += ["};"]
    with destination.open("x") as output:
        output.write("\n".join(lines) + "\n")
    return {"publishers": len(publishers), "services": len(services)}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    try:
        counts = render(args.output)
        print(json.dumps({"type": "artifact", "path": str(args.output), "entities": counts}))
    except (OSError, ValueError) as error:
        print(json.dumps({"type": "error", "message": str(error)}))
        raise SystemExit(1)
