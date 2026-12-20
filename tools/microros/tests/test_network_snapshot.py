"""Network snapshots must invalidate old contexts without duplicate-up churn."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
NETWORK_MODULE = ROOT / "Firmware/src/modules/utils/network"
NATIVE = Path(__file__).resolve().parent / "native"


class NetworkSnapshotTests(unittest.TestCase):
    def test_network_module_compiles_enabled_and_disabled_for_prime(self):
        firmware = ROOT / "Firmware"
        network = firmware / "Hal/network"
        includes = [network / "portable/NetworkInterface", network / "portable/Compiler/GCC",
                    network / "src", network / "services", network / "include", firmware / "RTOS/include",
                    firmware / "src", *sorted(path for path in (firmware / "src").rglob("*") if path.is_dir()),
                    firmware / "Hal/STM32H7xx_HAL_Driver", firmware / "Hal/STM32H7xx_HAL_Driver/cmsis"]
        flags = ["-std=gnu++14", "-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16", "-mfloat-abi=hard",
                 "-fno-exceptions", "-fno-rtti", "-DUSE_HAL_DRIVER", "-DCORE_CM7", "-DUSE_FULL_LL_DRIVER",
                 "-DBOARD_PRIME", "-DSTM32H745xx", "-DHSE_VALUE=25000000", "-DDRIVER_TMC", "-DNO_SD_DET",
                 "-Wall", "-Wshadow", "-Wundef"]
        for include in includes:
            flags += ["-I", str(include)]
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            for enabled in (False, True):
                built = subprocess.run(["arm-none-eabi-g++", *flags,
                                        *(["-DSMOOTHIE_MICROROS"] if enabled else []),
                                        "-c", str(NETWORK_MODULE / "Network.cpp"),
                                        "-o", str(Path(directory) / f"network-{enabled}.o")],
                                       text=True, capture_output=True, check=False)
                self.assertEqual(built.returncode, 0, built.stdout + built.stderr)

    def test_link_address_abort_and_generation_exhaustion(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            executable = Path(directory) / "network-snapshot"
            built = subprocess.run(["c++", "-std=c++14", "-Wall", "-Wextra", "-Werror",
                                    "-I", str(NETWORK_MODULE), str(NATIVE / "network_snapshot_test.cpp"),
                                    "-o", str(executable)], text=True, capture_output=True, check=False)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
            result = subprocess.run([str(executable)], text=True, capture_output=True, check=False)
            self.assertEqual(result.returncode, 0, f"network snapshot case {result.returncode}: {result.stderr}")
