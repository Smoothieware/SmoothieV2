#!/usr/bin/env python3
"""Render the NOT_READY service replies used until the command contracts (T05).

Included by more than one file, so the functions are inline. One function per MCU service, in the entity table's service order: take the
request (an untaken request keeps the wait set ready, so the ROS task would
spin), then answer NOT_READY on the response's own status path. Request and
response storage share one buffer, used one at a time, so static RAM is the
largest single storage type. Requires RosServiceStorage.inc beside it.
"""
import argparse
import json
from pathlib import Path

from endpoint_manifest import PUBLISHER_TYPES, SERVICE_TYPES, TOPIC_PROFILES

BEST_EFFORT_BUDGET = 1000  # bytes per sample, interface-v1.md "Message size limits"
MANIFEST = Path(__file__).resolve().parents[2] / "microros/endpoint-manifest.json"


def page_entries():
    """Entries per page of each publisher: 0 = not an array, else the largest
    count whose measured worst-case encoding fits the best-effort budget."""
    endpoints = {e["name"]: e for e in json.loads(MANIFEST.read_text())["endpoints"]}
    result = []
    for name, kind in PUBLISHER_TYPES.items():
        entry = endpoints[name]
        paging = entry.get("paging")
        if paging is None:
            result.append(8 if kind.endswith("StateArray") else 0)
            continue
        capacity, one, full = paging["capacity"], paging["max_single_entry_page_bytes"], entry["max_serialized_bytes"]
        per = -(-(full - one) // (capacity - 1))
        count = min(capacity, (BEST_EFFORT_BUDGET - (one - per)) // per)
        if count < 1:
            raise ValueError(f"{name}: one entry exceeds the best-effort budget")
        result.append(count)
    return result

MARKS = {
    "receipt": ["value.receipt.ingress = smoothie_interfaces__msg__Receipt__REJECTED;",
                "value.receipt.status = smoothie_interfaces__msg__Status__NOT_READY;"],
    "result": ["value.result.status = smoothie_interfaces__msg__Status__NOT_READY;"],
}


def first_response_field(package, service):
    parts = (package / "srv" / f"{service}.srv").read_text().split("---")
    if len(parts) != 2:
        raise ValueError("invalid service sections: " + service)
    for line in parts[1].splitlines():
        line = line.split("#", 1)[0].strip()
        if line and "=" not in line:
            return line.split()[1]
    raise ValueError("empty response: " + service)


def render(package, destination):
    if destination.exists():
        raise ValueError("refusing to overwrite existing service replies")
    lines = ["// Generated from the endpoint manifest; do not edit.",
             "#pragma once",
             "#include <new>", "#include <cstdint>",
             "#include <rcl/service.h>",
             "#include <smoothie_interfaces/msg/detail/receipt__struct.h>",
             "#include <smoothie_interfaces/msg/detail/status__struct.h>",
             '#include "RosServiceStorage.inc"']
    sizes, request_sizes = [], []
    for service in SERVICE_TYPES.values():
        field = first_response_field(package, service)
        if field not in MARKS:
            raise ValueError(f"no NOT_READY path for {service} response field {field}")
        request = f"Storage_smoothie_interfaces__srv__{service}_Request"
        response = f"Storage_smoothie_interfaces__srv__{service}_Response"
        sizes += [f"sizeof({request})", f"sizeof({response})"]
        request_sizes.append(f"sizeof({request})")
        lines += [f"inline bool reply_{service}(rcl_service_t *service, unsigned char *buffer)",
                  "{",
                  "    rmw_request_id_t id;",
                  f"    auto *request = new (buffer) {request}();",
                  "    request->bind();",
                  "    if (rcl_take_request(service, &id, &request->value) != RCL_RET_OK) return false;",
                  f"    auto *response = new (buffer) {response}();",
                  "    response->bind();",
                  *[f"    response->{mark}" for mark in MARKS[field]],
                  "    return rcl_send_response(service, &id, &response->value) == RCL_RET_OK;",
                  "}"]
    # Linear C++14 maximum (a recursive max evaluating itself twice is
    # exponential and exceeded GCC's constexpr limit, job 36270fc69f144bf7873a3edd4c3dfbad).
    lines += ["static constexpr size_t reply_sizes[] = {",
              *[f"    {size}," for size in sizes],
              "};",
              "static constexpr size_t request_sizes[] = {",
              *[f"    {size}," for size in request_sizes],
              "};",
              "template <size_t N> constexpr size_t reply_max_of(const size_t (&sizes)[N])",
              "{",
              "    size_t largest = 0;",
              "    for (size_t size : sizes) if (size > largest) largest = size;",
              "    return largest;",
              "}",
              "constexpr size_t reply_buffer_bytes = reply_max_of(reply_sizes);",
              # Index of each service in the entity table (and in opcodes).
              "enum RosServiceIndex : size_t {",
              *[f"    ros_service_{service} = {index}," for index, service in enumerate(SERVICE_TYPES.values())],
              "    ros_service_count",
              "};",
              "constexpr size_t request_buffer_bytes = reply_max_of(request_sizes);",
              # Publisher index (entity table order), rate and page size.
              "enum RosPublisherIndex : size_t {",
              *[f"    ros_publisher_{name.replace('/', '_')} = {index},"
                for index, name in enumerate(PUBLISHER_TYPES)],
              "    ros_publisher_count",
              "};",
              "static constexpr uint8_t ros_publisher_rate_hz[] = {"
              + ", ".join(str(TOPIC_PROFILES[name][2] or 0) for name in PUBLISHER_TYPES) + "};",
              "static constexpr uint8_t ros_publisher_page_entries[] = {"
              + ", ".join(map(str, page_entries())) + "};",
              "static constexpr size_t publisher_sizes[] = {",
              *[f"    sizeof(Storage_{kind.replace('/', '__')})," for kind in PUBLISHER_TYPES.values()],
              "};",
              "constexpr size_t publisher_buffer_bytes = reply_max_of(publisher_sizes);",
              "using ReplyFunction = bool (*)(rcl_service_t *, unsigned char *);",
              "static const ReplyFunction reply_not_ready_table[] = {",
              *[f"    reply_{service}," for service in SERVICE_TYPES.values()],
              "};"]
    with destination.open("x") as output:
        output.write("\n".join(lines) + "\n")
    return {"services": len(SERVICE_TYPES)}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--package", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    try:
        print(json.dumps({"type": "artifact", "path": str(args.output),
                          "replies": render(args.package, args.output)}))
    except (OSError, ValueError) as error:
        print(json.dumps({"type": "error", "message": str(error)}))
        raise SystemExit(1)
