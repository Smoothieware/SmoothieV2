#!/usr/bin/env python3
"""Reconcile the endpoint manifest, resource families, verification matrix and
test cases (T16). JSONL on stdout; exit 1 on any gap.

Usage: reconcile_coverage.py [--matrix verification-and-release.md]
The matrix is an internal planning file; without it the matrix check is skipped
(reported as a warning)."""
import argparse
import csv
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
TESTS = ROOT / "tools/microros/tests"
ROS = ROOT / "Firmware/src/modules/utils/microros"
CASES = ROOT / "tests/microros/cases.csv"
sys.path.insert(0, str(ROOT / "tools/microros"))
import endpoint_manifest  # noqa: E402

STATUSES = {"pass", "unverified-board"}
NON_TEST_COMMANDS = {"parity-current", "contracts-build", "board", "run"}


def matrix_rows(path):
    rows = []
    for line in path.read_text().splitlines():
        cell = line.split("|")[1].strip() if line.startswith("| ") else ""
        if re.search(r", T\d\d", cell):
            rows.append(cell)
    return rows


def gaps(matrix=None):
    found = []
    cases = list(csv.DictReader(CASES.open()))
    requirements = {c["requirement"] for c in cases}
    seen_ids = set()
    for c in cases:
        if c["case_id"] in seen_ids:
            found.append(("duplicate_case", c["case_id"]))
        seen_ids.add(c["case_id"])
        if c["status"] not in STATUSES:
            found.append(("bad_status", c["case_id"]))
        if c["status"] == "pass" and not (re.search(r"\b[0-9a-f]{32}\b", c["evidence_summary"]) and c["source_hash"]):
            found.append(("pass_without_evidence", c["case_id"]))
        for word in c["command"].split():
            if word not in NON_TEST_COMMANDS and not (TESTS / word).is_file():
                found.append(("missing_test_module", f"{c['case_id']}: {word}"))
    covered = {w for c in cases for w in c["command"].split()}
    for module in sorted(p.name for p in TESTS.glob("test_*.py")):
        if module not in covered:
            found.append(("orphan_test_module", module))
    sources = "".join(p.read_text() for p in sorted(ROS.glob("*.cpp")))
    for kind in sorted(set(endpoint_manifest.SERVICE_TYPES.values())):
        if f"set_service_handler(ros_service_{kind}," not in sources:
            found.append(("service_without_handler", kind))
    topics = (ROS / "RosTopicPublisher.cpp").read_text()
    for name in endpoint_manifest.PUBLISHER_TYPES:
        if not re.search(r"(publish\(|topic = )ros_publisher_" + name.replace("/", "_") + r"\b", topics):
            found.append(("topic_not_published", name))
    families = set(re.findall(r'"(axis|motor|temperature|extruder|output|input|tool|probe|cycle|rule|voltage)"',
                              (ROS / "MachineDiscovery.cpp").read_text()))
    documented = (ROOT / "documentation/micro-ros/interface-v1.md").read_text()
    for family in sorted(families):
        if f"| `{family}` |" not in documented:
            found.append(("undocumented_family", family))
    if matrix is not None:
        for row in matrix_rows(Path(matrix)):
            if row not in requirements:
                found.append(("matrix_row_without_case", row))
    return found, cases


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--matrix", help="verification-and-release.md")
    args = parser.parse_args()
    if args.matrix is None:
        print(json.dumps({"type": "warning", "message": "matrix not given; matrix rows not checked"}))
    found, cases = gaps(args.matrix)
    for kind, detail in found:
        print(json.dumps({"type": "error", "kind": kind, "detail": detail}))
    print(json.dumps({"type": "summary", "cases": len(cases),
                      "pass": sum(c["status"] == "pass" for c in cases),
                      "unverified_board": sum(c["status"] == "unverified-board" for c in cases),
                      "services": len(set(endpoint_manifest.SERVICE_TYPES.values())),
                      "publishers": len(endpoint_manifest.PUBLISHER_TYPES), "gaps": len(found)}))
    return 1 if found else 0


if __name__ == "__main__":
    sys.exit(main())
