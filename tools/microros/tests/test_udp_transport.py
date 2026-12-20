"""The session transport must retain sockets and preserve whole datagrams."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
ROS = ROOT / "Firmware/src/modules/utils/microros"
NATIVE = Path(__file__).resolve().parent / "native"

# lifecycle_sequence is one scenario whose steps build on each other; its exit
# code names the failed check.
SEQUENCE_CHECKS = {}
for codes, name in (((1, 2, 3, 4, 5, 6, 7, 20, 22, 26, 29), "open and bind lifecycle"),
                    ((8, 14), "whole datagram in and out"),
                    ((11, 12, 13), "receive timeouts and foreign drain"),
                    ((9, 10, 15, 34), "oversize, truncated, partial and foreign datagrams"),
                    ((16, 32, 33), "invalid arguments and non-owner calls"),
                    ((17, 18, 19, 21, 25, 28, 36, 37), "claim release, close requests and double close"),
                    ((23, 24, 27, 35, 38), "network generation change and option failure"),
                    ((30, 31), "empty and failed receive")):
    SEQUENCE_CHECKS.update(dict.fromkeys(codes, name))


class UdpTransportTests(unittest.TestCase):
    def test_transport_compiles_against_real_cortex_m7_stack(self):
        firmware = ROOT / "Firmware"
        network = firmware / "Hal/network"
        includes = [network / "portable/NetworkInterface", network / "portable/Compiler/GCC",
                    network / "src", network / "include", firmware / "RTOS/include",
                    firmware / "Hal/STM32H7xx_HAL_Driver", firmware / "Hal/STM32H7xx_HAL_Driver/cmsis"]
        flags = ["-std=gnu++14", "-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16", "-mfloat-abi=hard",
                 "-fno-exceptions", "-fno-rtti", "-DCORE_CM7", "-DSTM32H745xx", "-DSMOOTHIE_MICROROS",
                 "-Wall", "-Wextra", "-Werror"]
        for include in includes:
            flags += ["-I", str(include)]
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            built = subprocess.run(["arm-none-eabi-g++", *flags, "-c", str(ROS / "FreeRtosUdpTransport.cpp"),
                                    "-o", str(Path(directory) / "transport.o")],
                                   text=True, capture_output=True, check=False)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)

    def test_packet_bounds_timeouts_and_socket_ownership(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            executable = Path(directory) / "transport-test"
            built = subprocess.run(["c++", "-std=c++14", "-Wall", "-Wextra", "-Werror",
                                    "-DSMOOTHIE_MICROROS", "-I", str(NATIVE / "udp_fake"),
                                    "-I", str(ROOT / "Firmware/Hal/network/include"), "-I", str(ROS),
                                    str(ROS / "FreeRtosUdpTransport.cpp"),
                                    str(NATIVE / "udp_transport_test.cpp"), "-o", str(executable)],
                                   text=True, capture_output=True, check=False)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
            for case in ("lifecycle_sequence", "foreign_flood_drains", "release_keeps_socket"):
                with self.subTest(case=case):
                    result = subprocess.run([str(executable), case], text=True, capture_output=True, check=False)
                    code = result.returncode
                    what = SEQUENCE_CHECKS.get(code, "") if case == "lifecycle_sequence" else ""
                    self.assertEqual(code, 0, f"{case} check {code} ({what}): {result.stderr}")
