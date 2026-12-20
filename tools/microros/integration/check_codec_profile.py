#!/usr/bin/env python3
"""Run the three-type codec pilot as a whole ni-build job on ni-vm.

This does not qualify the complete interface package or board operation.
External headers and ARM library must come from the same recorded build.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import tempfile
import sys
from codec_fixture_model import emit, snake


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--headers", type=Path, required=True)
    parser.add_argument("--library", type=Path, required=True)
    parser.add_argument("--library-sha256", required=True)
    parser.add_argument("--full-inventory", action="store_true")
    parser.add_argument("--message-type", action="append", default=[],
                        help="Focused inventory subset; never counts as complete coverage")
    parser.add_argument("--diagnostic-codecs", type=Path, action="append", default=[],
                        help="Explicitly mixed link with regenerated package codecs; not clean-library qualification")
    parser.add_argument("--string-sequence-validation", action="store_true")
    parser.add_argument("--packet-reservation", action="store_true")
    parser.add_argument("--reliable-reply", action="store_true")
    parser.add_argument("--reliable-request", action="store_true")
    parser.add_argument("--standard-sources", type=Path)
    parser.add_argument("--standard-source-tree-sha256")
    args = parser.parse_args()
    if args.reliable_request and (args.reliable_reply or args.packet_reservation or args.full_inventory or args.string_sequence_validation or args.standard_sources):
        parser.error("--reliable-request is a separate stream characterization")
    if args.reliable_reply and (args.packet_reservation or args.full_inventory or args.string_sequence_validation or args.standard_sources):
        parser.error("--reliable-reply is a separate stream characterization")
    if args.packet_reservation and (args.full_inventory or args.string_sequence_validation or args.standard_sources):
        parser.error("--packet-reservation is a separate stream characterization")
    if args.message_type and not args.full_inventory:
        parser.error("--message-type requires --full-inventory")
    if args.standard_sources and (not args.full_inventory or args.string_sequence_validation):
        parser.error("--standard-sources requires the full-inventory mode")
    if hashlib.sha256(args.library.read_bytes()).hexdigest() != args.library_sha256:
        raise RuntimeError("candidate ARM library changed")
    root = Path(__file__).resolve().parents[3]
    firmware = root / "Firmware"
    arm = root / "tools/microros/tests/arm"
    profile = None
    if args.standard_sources:
        sys.path.insert(0, str(root / "tools/microros"))
        from check_sources import digest_tree
        if digest_tree(args.standard_sources) != args.standard_source_tree_sha256:
            raise RuntimeError("standard interface source tree differs from its pinned digest")
        profile_path = Path(__file__).with_name("standard_fixture_profile.json")
        profile = json.loads(profile_path.read_text())
        print(json.dumps({"type": "progress", "standard_fixture_profile_sha256": hashlib.sha256(profile_path.read_bytes()).hexdigest(),
                          "standard_source_tree_sha256": args.standard_source_tree_sha256}))
    with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
        executable = Path(directory) / "codec.elf"
        expected = {"ListResources_Response", "RunCycle_Request", "TemperatureState"}
        flags = ["-std=gnu11", "-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16", "-mfloat-abi=hard",
                 "-DCORE_CM7", "-DSTM32H745xx", "-DNDEBUG", "-ffunction-sections", "-fdata-sections",
                 "-nostartfiles", "--specs=nosys.specs", "-Wl,--gc-sections,--wrap=malloc,--wrap=_malloc_r",
                 "-T", str(arm / "codec_qemu.ld")]
        if args.full_inventory:
            expected = emit(root / "ros2/smoothie_interfaces", Path(directory) / "codec_inventory.inc", args.headers,
                            args.message_type, args.standard_sources, profile)
            flags += ["-DCODEC_FULL_INVENTORY", "-I", directory]
        roundtrips = 16
        if args.string_sequence_validation:
            expected = {"string_sequence_validation"}
            roundtrips = 0
            flags += ["-DCODEC_STRING_SEQUENCE_VALIDATION"]
        if args.packet_reservation:
            expected = {"packet_reservation"}
            roundtrips = 0
            flags += ["-DCODEC_PACKET_RESERVATION"]
        if args.reliable_reply:
            expected = {"reliable_reply"}
            roundtrips = 0
            flags += ["-DCODEC_RELIABLE_REPLY"]
        if args.reliable_request:
            expected = {"reliable_request"}
            roundtrips = 0
            flags += ["-DCODEC_RELIABLE_REQUEST"]
        for include in (args.headers, firmware / "RTOS/include", firmware / "Hal/STM32H7xx_HAL_Driver",
                        firmware / "Hal/STM32H7xx_HAL_Driver/cmsis"):
            flags += ["-I", str(include)]
        generated = []
        for codecs in args.diagnostic_codecs:
            if codecs.name == 'smoothie_interfaces':
                source_files = [path for path in (root / 'ros2/smoothie_interfaces').rglob('*')
                                if path.suffix in {'.msg', '.srv', '.action'}]
                expected_files = {str(Path(path.parent.name) / 'detail/microxrcedds' / (snake(path.stem) + '__type_support_c.c'))
                                  for path in source_files}
            elif codecs.name == 'diagnostic_msgs':
                expected_files = {'msg/detail/microxrcedds/' + snake(name) + '__type_support_c.c'
                                  for name in ('DiagnosticArray', 'DiagnosticStatus', 'KeyValue')}
            else:
                raise RuntimeError('unsupported diagnostic codec package')
            files = sorted(codecs.rglob("*__type_support_c.c"))
            if {str(path.relative_to(codecs)) for path in files} != expected_files:
                raise RuntimeError("diagnostic codec source inventory is incomplete")
            generated.extend(files)
            flags += ["-O2", "-I", str(codecs.parent)]
        command = ["arm-none-eabi-gcc", *flags, str(arm / "codec_profile_test.c"),
                   *map(str, generated),
                   str(firmware / "RTOS/src/heap_useNewlib.c"), "-Wl,--start-group", str(args.library),
                   "-lc", "-lm", "-lnosys", "-lgcc", "-Wl,--end-group", "-o", str(executable)]
        built = subprocess.run(command, text=True, capture_output=True, check=False)
        if built.returncode:
            raise RuntimeError(f"codec compile exited {built.returncode}: {built.stdout}{built.stderr}")
        if built.stdout or built.stderr:
            print(json.dumps({"type": "warning", "stage": "codec_compile", "message": built.stdout + built.stderr}))
        result = subprocess.run(["qemu-system-arm", "-M", "mps2-an500", "-cpu", "cortex-m7", "-nographic",
                                 "-semihosting-config", "enable=on,target=native", "-kernel", str(executable)],
                                text=True, capture_output=True, check=False, timeout=30)
        records = []
        for line in (result.stdout + result.stderr).splitlines():
            try:
                record = json.loads(line)
            except json.JSONDecodeError:
                print(json.dumps({"type": "warning", "stage": "emulator", "message": line}))
                continue
            records.append(record)
            print(json.dumps(record))
        if result.returncode:
            raise RuntimeError(f"codec emulator exited {result.returncode}")
        completed = {record.get("message_type") for record in records if record.get("type") == "result"}
        if (completed != expected or len(records) != len(expected) or
                any(record.get("type") != "result" or record.get("roundtrips") != roundtrips for record in records)):
            raise RuntimeError("codec check did not complete its exact generated inventory")
        print(json.dumps({"type": "summary", "message_types": len(expected), "roundtrips": roundtrips * len(expected),
                          "clean_library_codecs": not bool(args.diagnostic_codecs), "status": "passed"}))


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, ValueError, KeyError, subprocess.TimeoutExpired) as error:
        print(json.dumps({"type": "error", "message": str(error)}))
        raise SystemExit(1)
