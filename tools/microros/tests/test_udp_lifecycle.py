"""Pending network events must retain ownership until the IP task acknowledges close."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
NETWORK = ROOT / "Firmware/Hal/network"
NATIVE = Path(__file__).resolve().parent / "native"


class UdpLifecycleTests(unittest.TestCase):
    def test_real_receive_path_drops_excess_and_recovers(self):
        firmware = ROOT / "Firmware"
        arm = Path(__file__).resolve().parent / "arm"
        includes = [NETWORK / "portable/NetworkInterface", NETWORK / "portable/Compiler/GCC",
                    NETWORK / "src", NETWORK / "include", firmware / "RTOS/include",
                    firmware / "Hal/STM32H7xx_HAL_Driver", firmware / "Hal/STM32H7xx_HAL_Driver/cmsis"]
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            executable = Path(directory) / "receive.elf"
            flags = ["-std=gnu11", "-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16", "-mfloat-abi=hard",
                     "-DCORE_CM7", "-DSTM32H745xx", "-DSMOOTHIE_MICROROS", "-ffunction-sections",
                     "-fdata-sections", "-nostartfiles", "--specs=nosys.specs", "-Wl,--gc-sections",
                     "-T", str(arm / "newlib_qemu.ld")]
            for include in includes:
                flags += ["-I", str(include)]
            built = subprocess.run(["arm-none-eabi-gcc", *flags, str(arm / "udp_receive_test.c"),
                                    str(NETWORK / "FreeRTOS_UDP_IP.c"),
                                    str(NETWORK / "FreeRTOS_UdpLifecycle.c"),
                                    str(firmware / "RTOS/src/list.c"), "-o", str(executable)],
                                   text=True, capture_output=True, check=False)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
            result = subprocess.run(["qemu-system-arm", "-M", "mps2-an500", "-cpu", "cortex-m7",
                                     "-nographic", "-semihosting-config", "enable=on,target=native",
                                     "-kernel", str(executable)], text=True, capture_output=True,
                                    check=False, timeout=15)
            self.assertEqual(result.returncode, 0, f"receive case {result.returncode}: {result.stdout}{result.stderr}")

    def test_real_stack_dispatch_compiles_for_cortex_m7(self):
        firmware = ROOT / "Firmware"
        includes = [NETWORK / "portable/NetworkInterface", NETWORK / "portable/Compiler/GCC",
                    NETWORK / "src", NETWORK / "include", firmware / "RTOS/include",
                    firmware / "Hal/STM32H7xx_HAL_Driver", firmware / "Hal/STM32H7xx_HAL_Driver/cmsis"]
        flags = ["-std=gnu11", "-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16", "-mfloat-abi=hard",
                 "-DUSE_HAL_DRIVER", "-DCORE_CM7", "-DUSE_FULL_LL_DRIVER", "-DBOARD_PRIME",
                 "-DSTM32H745xx", "-DHSE_VALUE=25000000", "-DDRIVER_TMC", "-DNO_SD_DET"]
        for include in includes:
            flags += ["-I", str(include)]
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            for enabled in (False, True):
                for source in ("FreeRTOS_IP.c", "FreeRTOS_UdpLifecycle.c", "FreeRTOS_UDP_IP.c", "FreeRTOS_Sockets.c"):
                    target = Path(directory) / (source + str(enabled) + ".o")
                    built = subprocess.run(["arm-none-eabi-gcc", *flags,
                                            *(["-DSMOOTHIE_MICROROS"] if enabled else []),
                                            "-c", str(NETWORK / source), "-o", str(target)],
                                           text=True, capture_output=True, check=False)
                    self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
                    symbols = subprocess.run(["arm-none-eabi-nm", "-u", str(target)],
                                             text=True, capture_output=True, check=False)
                    self.assertEqual(symbols.returncode, 0, symbols.stderr)
                    self.assertNotIn("__atomic_", symbols.stdout)

    def test_queue_saturation_and_delayed_close_acknowledgement(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            executable = Path(directory) / "udp-lifecycle-test"
            built = subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-DSMOOTHIE_MICROROS",
                                    "-I", str(NATIVE / "udp_fake"), "-I", str(NETWORK / "include"),
                                    str(NETWORK / "FreeRTOS_UdpLifecycle.c"), str(NATIVE / "udp_lifecycle_test.c"),
                                    "-o", str(executable)], text=True, capture_output=True, check=False)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
            result = subprocess.run([str(executable)], text=True, capture_output=True, check=False)
            self.assertEqual(result.returncode, 0, f"UDP lifecycle case {result.returncode}: {result.stderr}")
