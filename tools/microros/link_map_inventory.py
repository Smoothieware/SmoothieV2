"""RAM inventory of the firmware link map: kept objects by region and owner.

Counts only sections the linker kept (the "Discarded input sections" list is
ignored), so duplicated COMDAT statics are not double counted. Regions follow
the output section: `.data`/`.bss` are AXI SRAM (the heap shares it),
`.dtcm_bss` is DTCM, `.sram_1_bss` is SRAM_1.

Output: one JSONL `result` line (regions, owners, the largest objects),
exit status 0 or 1.
"""
import argparse
import json
import sys
from pathlib import Path

from check_ram_map import ram_inputs

REGIONS = {".data": "axi", ".bss": "axi", ".dtcm_bss": "dtcm", ".sram_1_bss": "sram_1"}


def owner(obj):
    if "libmicroros.a(" in obj:
        return "micro-ROS library"
    if "/modules/utils/microros/" in obj:
        return "micro-ROS module"
    return "other"


def inventory(lines, top=40):
    regions = {"axi": 0, "dtcm": 0, "sram_1": 0}
    owners = {}
    rows = []
    for output, section, size, obj in ram_inputs(lines):
        if not size:
            continue
        region = REGIONS[output]
        regions[region] += size
        name = owner(obj)
        owners[name] = owners.get(name, 0) + size
        rows.append({"size": size, "region": region, "section": section, "object": obj.split("/")[-1], "owner": name})
    rows.sort(key=lambda row: -row["size"])
    return {"regions": regions, "owners": owners, "top": rows[:top]}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", type=Path)
    parser.add_argument("--top", type=int, default=40)
    args = parser.parse_args(argv)
    try:
        with args.map.open(errors="replace") as lines:
            result = inventory(lines, args.top)
    except OSError as error:
        print(json.dumps({"type": "error", "message": str(error)}))
        return 1
    print(json.dumps({"type": "result", "check": "link_map_inventory", "map": str(args.map), **result}))
    return 0


if __name__ == "__main__":
    sys.exit(main())
