#!/usr/bin/env python3
"""Execute generated ROS message allocation on Cortex-M7 through ni-build.

This is a synthetic allocation/release fixture, not an RMW session, an Agent
test, firmware memory-fit evidence or board verification.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import tempfile
from check_allocator import run


def build_fixture(root, headers, library, executable, mode="allocation", check_cancel_status=False, entity_fault=None, context_fault=None, wait_set=False, wait_set_fault=None):
    firmware = root / "Firmware"
    ros = firmware / "src/modules/utils/microros"
    arm = root / "tools/microros/tests/arm"
    defines = {"allocation": None, "options": "ALLOCATOR_INIT_OPTIONS",
               "context": "ALLOCATOR_CONTEXT_FAILURE", "agent": "ALLOCATOR_CONTEXT_AGENT", "graph": "ALLOCATOR_CONTEXT_AGENT"}
    if mode not in defines:
        raise ValueError("unknown allocator fixture mode")
    flags = ["-std=gnu++14", "-DSMOOTHIE_MICROROS", "-mcpu=cortex-m7", "-mthumb",
             "-mfpu=fpv5-d16", "-mfloat-abi=hard", "-DCORE_CM7", "-DSTM32H745xx",
             "-fno-exceptions", "-fno-rtti", "-ffunction-sections", "-fdata-sections",
             "-nostartfiles", "--specs=nosys.specs", "-Wl,--gc-sections",
             "-T", str(arm / "codec_qemu.ld")]
    if defines[mode]:
        flags += ["-D" + defines[mode], "-I", str(firmware / "RTOS/include")]
    if mode == "graph":
        flags += ["-DALLOCATOR_CONTEXT_GRAPH", "-I", str(executable.parent)]
    if check_cancel_status:
        flags += ["-DAGENT_CHECK_CANCEL_STATUS", "-Wl,--wrap=uxr_buffer_cancel_data",
                  "-Wl,--wrap=uxr_run_session_until_all_status"]
    if entity_fault:
        fault = {"init": 1, "service_fini": 2, "publisher_fini": 3}[entity_fault]
        flags += ["-DAGENT_ENTITY_FAULTS=" + str(fault)]
        for function in ("rcl_publisher_init", "rcl_service_init", "rcl_publisher_fini", "rcl_service_fini"):
            flags += ["-Wl,--wrap=" + function]
    if context_fault:
        fault = {"node": 1, "clock": 2, "shutdown": 3, "context": 4}[context_fault]
        flags += ["-DAGENT_CONTEXT_FAULT=" + str(fault)]
        for function in ("rcl_node_fini", "rcl_clock_fini", "rcl_shutdown", "rcl_context_fini"):
            flags += ["-Wl,--wrap=" + function]
    if wait_set_fault:
        number, symbol = {"init_retry": (1, "rcl_wait_set_init"), "init_quarantine": (2, "rcl_wait_set_init"),
                          "fini": (3, "rcl_wait_set_fini"), "wait_once": (4, "rcl_wait")}[wait_set_fault]
        flags += ["-DAGENT_WAIT_SET_FAULT=" + str(number), "-Wl,--wrap=" + symbol]
    for name in ("malloc", "calloc", "realloc", "free", "_malloc_r", "_calloc_r", "_realloc_r", "_free_r"):
        flags += ["-Wl,--wrap=" + name]
    for include in (headers, ros, firmware / "Hal/STM32H7xx_HAL_Driver",
                    firmware / "Hal/STM32H7xx_HAL_Driver/cmsis"):
        flags += ["-I", str(include)]
    context_sources = [str(ros / "RosContext.cpp")] if mode in {"context", "agent", "graph"} else []
    if mode == "graph":
        context_sources += [str(ros / "RosEntities.cpp")]
    if wait_set:
        flags += ["-DAGENT_WAIT_SET"]
        context_sources += [str(ros / "RosWaitSet.cpp")]
    if mode in {"agent", "graph"}:
        flags += ["-DALLOCATOR_PRODUCTION_CLOCK", "-I", str(firmware / "src"),
                  "-I", str(root / "microros/port/include")]
        context_sources += [str(root / "Firmware/src/modules/utils/microros/RosRcutilsClock.cpp")]
    run(["arm-none-eabi-g++", *flags, str(ros / "RosMemory.cpp"), str(ros / "RosAllocator.cpp"), *context_sources,
         str(arm / "allocator_qemu_test.cpp"), "-Wl,--start-group", str(library),
         "-lc", "-lm", "-lnosys", "-lgcc", "-Wl,--end-group", "-o", str(executable)])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--headers", type=Path, required=True)
    parser.add_argument("--library", type=Path, required=True)
    parser.add_argument("--library-sha256", required=True)
    parser.add_argument("--init-options", action="store_true",
                        help="Test actual rcl option finalization and capacity-failure reuse")
    parser.add_argument("--context-failure", action="store_true",
                        help="Test production context cleanup after actual RMW transport failure")
    args = parser.parse_args()
    if args.init_options and args.context_failure:
        parser.error("select one lifecycle fixture")
    if hashlib.sha256(args.library.read_bytes()).hexdigest() != args.library_sha256:
        raise RuntimeError("candidate ARM library changed")
    root = Path(__file__).resolve().parents[3]
    with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
        executable = Path(directory) / "allocator.elf"
        mode = "context" if args.context_failure else "options" if args.init_options else "allocation"
        build_fixture(root, args.headers, args.library, executable, mode)
        run(["qemu-system-arm", "-M", "mps2-an500", "-cpu", "cortex-m7", "-nographic",
             "-semihosting-config", "enable=on,target=native", "-kernel", str(executable)], timeout=30)
        print(json.dumps({"type": "result", "check": "rcl_context_failure_cleanup_cortex_m7" if args.context_failure
                          else "rcl_init_options_reuse_cortex_m7" if args.init_options
                          else "generated_message_pool_reuse_cortex_m7",
                          "cycles": 100 if args.context_failure else 1 if args.init_options else 1000,
                          "status": "passed", "synthetic": True}))


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, KeyError, subprocess.TimeoutExpired) as error:
        print(json.dumps({"type": "error", "message": str(error)}))
        raise SystemExit(1)
