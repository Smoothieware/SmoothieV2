"""A returning allocation-failure hook must not leave the scheduler suspended."""

import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
NATIVE = Path(__file__).resolve().parent / "native"
ARM = Path(__file__).resolve().parent / "arm"


class NewlibHeapTests(unittest.TestCase):
    def test_exhaustion_restores_scheduler_and_allows_later_allocations(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            executable = Path(directory) / "heap-test"
            command = ["cc", "-std=c11", "-ffunction-sections", "-fdata-sections",
                       "-Wl,--gc-sections", "-I", str(NATIVE / "newlib_fake"),
                       "-I", str(ROOT / "Firmware/RTOS/src"),
                       str(NATIVE / "newlib_sbrk_test.c"), "-o", str(executable)]
            built = subprocess.run(command, text=True, capture_output=True, check=False)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
            result = subprocess.run([str(executable)], text=True, capture_output=True, check=False)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_arm_newlib_exhaustion_preserves_scheduler_and_allocator(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            executable = Path(directory) / "heap-test.elf"
            command = ["arm-none-eabi-gcc", "-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16",
                       "-mfloat-abi=hard", "-DNDEBUG", "-ffunction-sections", "-fdata-sections",
                       "-I", str(ARM / "freertos_fake"), "-nostartfiles", "--specs=nosys.specs",
                       "-Wl,--gc-sections,--wrap=malloc,--wrap=_malloc_r", "-T", str(ARM / "newlib_qemu.ld"),
                       str(ARM / "newlib_malloc_test.c"), str(ROOT / "Firmware/RTOS/src/heap_useNewlib.c"),
                       "-o", str(executable)]
            built = subprocess.run(command, text=True, capture_output=True, check=False)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
            result = subprocess.run(["qemu-system-arm", "-M", "mps2-an500", "-cpu", "cortex-m7",
                                     "-nographic", "-semihosting-config", "enable=on,target=native",
                                     "-kernel", str(executable)], text=True, capture_output=True,
                                    check=False, timeout=15)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


if __name__ == "__main__":
    unittest.main()
