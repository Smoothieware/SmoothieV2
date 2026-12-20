"""SD card reads must not share a data-cache line between DMA and other data."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
NATIVE = Path(__file__).parent / "native"


class SdReadTests(unittest.TestCase):
    def test_dma_targets_are_cache_line_aligned(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            executable = Path(directory) / "sd-read"
            # compile a copy: beside the original, its quoted includes would find the real board headers
            shutil.copy(ROOT / "Firmware/Hal/sdmmc/src/sd_diskio_dma_rtos.c", directory)
            # the driver casts pointers to uint32_t for its 4-byte checks
            build = subprocess.run(["cc", "-std=gnu11", "-Wno-pointer-to-int-cast", "-I", str(NATIVE / "sd_stubs"),
                                    "-I", directory, str(NATIVE / "sd_read_test.c"),
                                    "-o", str(executable)], text=True, capture_output=True, check=False)
            self.assertEqual(build.returncode, 0, build.stdout + build.stderr)
            result = subprocess.run([str(executable)], text=True, capture_output=True, check=False)
            print(result.stdout.strip()[-1500:])
            self.assertEqual(result.returncode, 0, result.stdout[-1500:] + result.stderr)


if __name__ == "__main__":
    unittest.main()
