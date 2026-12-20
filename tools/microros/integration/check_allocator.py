#!/usr/bin/env python3
"""Run on ni-vm through ni-build against the pinned rcutils allocator source.

The supplied source is upstream, before candidate patches. This checks the
default-state correction and the actual consumer without changing that input.
It does not qualify a full middleware library or session lifecycle.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile


def run(command, **kwargs):
    result = subprocess.run(command, text=True, capture_output=True, check=False, **kwargs)
    if result.returncode:
        raise RuntimeError(f"{command[0]} exited {result.returncode}:\n{result.stdout}{result.stderr}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--headers", type=Path, required=True)
    parser.add_argument("--allocator-source", type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[3]
    ros = root / "Firmware/src/modules/utils/microros"
    for path, expected in {
        args.allocator_source: "dce7982395ae5981f01fc42af7486d7fd9f608b8af0178750d4baaddb82a2e32",
        args.headers / "rcutils/allocator.h": "d4bb688bd563d2c188f929e5adda92775b2f7cc7d51ccdd692f78e9d52c78003",
    }.items():
        if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            raise RuntimeError(f"pinned rcutils allocator input changed: {path}")
    with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
        work = Path(directory)
        (work / "src").mkdir()
        shutil.copy2(args.allocator_source, work / "src/allocator.c")
        run(["patch", "--batch", "--fuzz=0", "-p1", "-i",
             str(root / "microros/patches/rcutils-default-allocator-state.patch")], cwd=work)
        client = work / "allocator.o"
        run(["cc", "-std=c11", "-fsanitize=address,undefined", "-I", str(args.headers),
             "-c", str(work / "src/allocator.c"), "-o", str(client)])
        executable = work / "allocator-test"
        run(["c++", "-std=c++14", "-DSMOOTHIE_MICROROS", "-Wall", "-Wextra", "-Werror",
             "-fsanitize=address,undefined", "-I", str(args.headers), "-I", str(ros),
             str(ros / "RosMemory.cpp"), str(ros / "RosAllocator.cpp"),
             str(root / "tools/microros/tests/native/ros_allocator_test.cpp"),
             str(client), "-o", str(executable)])
        run([str(executable)])
        print(json.dumps({"type": "result", "check": "pinned_rcutils_allocator_pool", "status": "passed"}))
        run(["arm-none-eabi-g++", "-std=gnu++14", "-DSMOOTHIE_MICROROS", "-mcpu=cortex-m7",
             "-mthumb", "-mfpu=fpv5-d16", "-mfloat-abi=hard", "-fno-exceptions", "-fno-rtti",
             "-Wall", "-Wextra", "-Werror", "-I", str(args.headers), "-I", str(ros),
             "-c", str(ros / "RosAllocator.cpp"), "-o", str(work / "allocator-arm.o")])
        print(json.dumps({"type": "result", "check": "cortex_m7_allocator_adapter", "status": "passed"}))


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, KeyError) as error:
        print(json.dumps({"type": "error", "message": str(error)}))
        raise SystemExit(1)
