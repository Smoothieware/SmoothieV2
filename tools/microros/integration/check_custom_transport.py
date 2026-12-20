#!/usr/bin/env python3
"""Dispatch-only check against the pinned, externally supplied XRCE client.

Keep upstream sources outside the firmware checkout. Run this whole check on
ni-vm through ni-build with the candidate headers and source in its snapshot.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import tempfile


def run(command):
    result = subprocess.run(command, text=True, capture_output=True, check=False)
    if result.returncode:
        raise RuntimeError(f"{command[0]} exited {result.returncode}:\n{result.stdout}{result.stderr}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--headers", type=Path, required=True)
    parser.add_argument("--client-source", type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[3]
    ros = root / "Firmware/src/modules/utils/microros"
    native = root / "tools/microros/tests/native"
    pinned = {
        args.headers / "uxr/client/profile/transport/custom/custom_transport.h":
            "02b5d527bddb5ac4dc961b78b53cc792164f91dbdaee0f7ee5808d5f8461ab66",
        args.client_source: "ba3227ccca2003726eebe5a24e33e48445cf559743103edaf45c6aafb1155c1f",
    }
    for path, expected in pinned.items():
        if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            raise RuntimeError(f"candidate client input changed: {path}")
    with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
        work = Path(directory)
        client = work / "custom-client.o"
        run(["cc", "-std=c11", "-I", str(args.headers), "-c", str(args.client_source), "-o", str(client)])
        executable = work / "custom-transport"
        run(["c++", "-std=c++14", "-Wall", "-Wextra", "-Werror", "-DSMOOTHIE_MICROROS",
             "-I", str(args.headers), "-I", str(native / "udp_fake"),
             "-I", str(root / "Firmware/Hal/network/include"), "-I", str(ros),
             str(ros / "FreeRtosUdpTransport.cpp"), str(ros / "RosCustomTransport.cpp"),
             str(native / "custom_transport_test.cpp"), str(client), "-o", str(executable)])
        run([str(executable)])
        print(json.dumps({"type": "result", "check": "pinned_custom_transport_callbacks", "status": "passed"}))
        firmware = root / "Firmware"
        network = firmware / "Hal/network"
        includes = [args.headers, network / "portable/NetworkInterface", network / "portable/Compiler/GCC",
                    network / "src", network / "include", firmware / "RTOS/include",
                    firmware / "Hal/STM32H7xx_HAL_Driver", firmware / "Hal/STM32H7xx_HAL_Driver/cmsis"]
        flags = ["-std=gnu++14", "-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16", "-mfloat-abi=hard",
                 "-fno-exceptions", "-fno-rtti", "-DCORE_CM7", "-DSTM32H745xx", "-DSMOOTHIE_MICROROS",
                 "-Wall", "-Wextra", "-Werror"]
        for include in includes:
            flags += ["-I", str(include)]
        run(["arm-none-eabi-g++", *flags, "-c", str(ros / "RosCustomTransport.cpp"),
             "-o", str(work / "callback-arm.o")])
        print(json.dumps({"type": "result", "check": "cortex_m7_custom_callbacks", "status": "passed"}))


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, KeyError) as error:
        print(json.dumps({"type": "error", "message": str(error)}))
        raise SystemExit(1)
