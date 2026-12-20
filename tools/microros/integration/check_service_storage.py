#!/usr/bin/env python3
"""Check generated bounded service storage against real headers on ni-vm.

Native sanitizer execution and Cortex-M7 compilation check borrowed backing
layout, nested string terminators and rebind. An explicit library additionally
checks every service request/reply at empty and maximum sizes without global
heap calls on Cortex-M7 emulation. Malformed-input decoding into this backing,
executor lifetimes, simultaneous memory use and board RAM fit remain unverified.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools/microros"))
from render_service_storage import render
from endpoint_manifest import SERVICE_TYPES
from service_storage_fixture import emit


def run(command):
    result = subprocess.run(command, capture_output=True, text=True)
    if result.returncode:
        raise RuntimeError(f"{command[0]} exited {result.returncode}:\n{result.stdout}{result.stderr}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headers", type=Path, required=True)
    parser.add_argument("--library", type=Path)
    parser.add_argument("--library-sha256")
    args = parser.parse_args()
    if bool(args.library) != bool(args.library_sha256):
        parser.error("--library and --library-sha256 must be supplied together")
    if args.library and hashlib.sha256(args.library.read_bytes()).hexdigest() != args.library_sha256:
        raise ValueError("candidate ARM library changed")
    with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
        work = Path(directory)
        counts = render(ROOT / "ros2/smoothie_interfaces", work / "RosServiceStorage.inc")
        all_storage = work / "all.cpp"
        lines = ['#include "RosServiceStorage.inc"', 'void bind_all_service_storage() {']
        for service in SERVICE_TYPES.values():
            for suffix in ["Request", "Response"]:
                lines.append('{ Storage_smoothie_interfaces__srv__' + service + '_' + suffix +
                             ' storage; storage.bind(); if(!storage.valid()) __builtin_trap(); }')
        all_storage.write_text("\n".join(lines + ["}"]) + "\n")
        source = ROOT / "tools/microros/tests/native/ros_service_storage_test.cpp"
        executable = work / "storage"
        includes = ["-I", str(work), "-I", str(args.headers)]
        run(["c++", "-std=c++14", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
             *includes, str(source), str(all_storage), "-o", str(executable)])
        run([str(executable)])
        copy_source = work / "copy.cpp"
        copy_source.write_text('#include "RosServiceStorage.inc"\nint main() { '
                               'Storage_smoothie_interfaces__srv__Move_Request original; '
                               'auto copy = original; (void)copy; }\n')
        copied = subprocess.run(["c++", "-std=c++14", *includes, "-c", str(copy_source),
                                 "-o", str(work / "copy.o")], capture_output=True, text=True)
        if copied.returncode == 0:
            raise RuntimeError("service storage permits copying borrowed backing pointers")
        run(["arm-none-eabi-g++", "-std=gnu++14", "-mcpu=cortex-m7", "-mthumb",
             "-mfpu=fpv5-d16", "-mfloat-abi=hard", "-fno-exceptions", "-fno-rtti",
             "-Wall", "-Wextra", "-Werror", *includes, "-c", str(source), "-o", str(work / "storage.o")])
        if args.library:
            types = emit(ROOT / "ros2/smoothie_interfaces", work / "service_storage_codecs.inc")
            arm = ROOT / "tools/microros/tests/arm"
            executable = work / "storage.elf"
            flags = ["-std=gnu++14", "-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16",
                     "-mfloat-abi=hard", "-DCORE_CM7", "-DSTM32H745xx", "-fno-exceptions", "-fno-rtti",
                     "-ffunction-sections", "-fdata-sections", "-nostartfiles", "--specs=nosys.specs",
                     "-Wl,--gc-sections", "-T", str(arm / "codec_qemu.ld")]
            for function in ["malloc", "calloc", "realloc", "free", "_malloc_r", "_calloc_r", "_realloc_r", "_free_r"]:
                flags.append("-Wl,--wrap=" + function)
            hal = ROOT / "Firmware/Hal/STM32H7xx_HAL_Driver"
            run(["arm-none-eabi-g++", *flags, *includes, "-I", str(hal), "-I", str(hal / "cmsis"),
                 str(source), str(all_storage), str(arm / "service_storage_qemu.cpp"),
                 "-Wl,--start-group", str(args.library), "-lc", "-lm", "-lnosys", "-lgcc", "-Wl,--end-group",
                 "-o", str(executable)])
            run(["qemu-system-arm", "-M", "mps2-an500", "-cpu", "cortex-m7", "-nographic",
                 "-semihosting-config", "enable=on,target=native", "-kernel", str(executable)])
            print(json.dumps({"type": "result", "check": "preallocated_service_codec_cortex_m7",
                              "status": "passed", "types": types, "roundtrips": types * 16,
                              "global_heap_calls": 0, "synthetic": True}))
        print(json.dumps({"type": "result", "check": "bounded_service_storage", "status": "passed", **counts}))


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, RuntimeError, KeyError) as error:
        print(json.dumps({"type": "error", "message": str(error)}))
        raise SystemExit(1)
