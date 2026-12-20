"""T05 command admission core: inbox slots, deduplication, history and lease."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
ROS = ROOT / "Firmware/src/modules/utils/microros"
CASES = ("queue_full_immediate_capacity", "expired_before_apply", "same_key_same_result_once",
         "same_key_other_payload_conflict", "retention_full_reject_no_evict",
         "expired_record_retry_rejected_by_high_water", "out_of_order_old_sequence_denied",
         "session_pool_full_no_tombstone_eviction", "old_boot_never_replay", "local_job_blocks_acquire",
         "legacy_mutation_busy_under_ros", "response_loss_get_request",
         "renewal_reserved_under_ordinary_exhaustion", "queue_copies_payload",
         "renewal_survives_100ms_pump_cadence", "priority_owner_request_reserved",
         "session_history_isolation", "tracker_fits_budget")


class CommandCoreTests(unittest.TestCase):
    def test_cases(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            executable = Path(directory) / "command-core"
            sources = [Path(__file__).parent / "native/command_core_test.cpp"]
            sources += [ROS / f"{name}.cpp" for name in ("CommandInbox", "OperationTracker", "ControlAuthority", "SafetySupervisor")]
            build = subprocess.run(["c++", "-std=c++14", "-Wall", "-Wextra", "-Werror", "-I", str(ROS),
                                    *map(str, sources), "-o", str(executable)],
                                   text=True, capture_output=True, check=False)
            self.assertEqual(build.returncode, 0, build.stdout + build.stderr)
            for case in CASES:
                with self.subTest(case=case):
                    result = subprocess.run([str(executable), case], text=True, capture_output=True, check=False)
                    self.assertEqual(result.returncode, 0, f"{case} {result.returncode}: {result.stderr}")

    def test_legacy_lines_allowed_under_ros(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            executable = Path(directory) / "legacy"
            build = subprocess.run(["c++", "-std=c++14", "-Wall", "-Wextra", "-Werror", "-I", str(ROS),
                                    str(Path(__file__).parent / "native/legacy_admission_test.cpp"),
                                    "-o", str(executable)], text=True, capture_output=True, check=False)
            self.assertEqual(build.returncode, 0, build.stdout + build.stderr)
            result = subprocess.run([str(executable)], text=True, capture_output=True, check=False)
            self.assertEqual(result.returncode, 0, result.stderr)

    def test_core_compiles_for_cortex_m7_without_ros_headers(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            for name in ("CommandInbox", "OperationTracker", "ControlAuthority"):
                built = subprocess.run(["arm-none-eabi-g++", "-std=gnu++14", "-mcpu=cortex-m7", "-mthumb",
                                        "-fno-exceptions", "-fno-rtti", "-Wall", "-Wextra", "-Werror", "-O2",
                                        "-c", str(ROS / f"{name}.cpp"), "-o", str(Path(directory) / f"{name}.o")],
                                       text=True, capture_output=True, check=False)
                self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
