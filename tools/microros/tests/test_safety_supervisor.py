"""T06 safety core: supervisor latch, sink policy, fault clearing, operation states."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
ROS = ROOT / "Firmware/src/modules/utils/microros"
CASES = ("lease_expires_while_command_thread_blocked", "halt_during_partial_move", "fault_overrides_renew_race",
         "observer_disconnect_preserves_local_job", "owned_heater_off_on_loss", "cooling_fan_safe_on",
         "reconnect_no_auto_rearm", "clear_fault_cause_present_denied", "operation_states",
         "armed_without_live_lease_halts")


class SafetySupervisorTests(unittest.TestCase):
    def test_cases(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            executable = Path(directory) / "safety-supervisor"
            sources = [Path(__file__).parent / "native/safety_supervisor_test.cpp"]
            sources += [ROS / f"{name}.cpp" for name in ("SafetySupervisor", "ControlAuthority")]
            build = subprocess.run(["c++", "-std=c++14", "-Wall", "-Wextra", "-Werror", "-pthread", "-I", str(ROS),
                                    *map(str, sources), "-o", str(executable)],
                                   text=True, capture_output=True, check=False)
            self.assertEqual(build.returncode, 0, build.stdout + build.stderr)
            for case in CASES:
                with self.subTest(case=case):
                    result = subprocess.run([str(executable), case], text=True, capture_output=True, check=False)
                    print(case, result.stdout.strip())
                    self.assertEqual(result.returncode, 0, f"{case} {result.returncode}: {result.stderr}")

    def test_core_compiles_for_cortex_m7(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            built = subprocess.run(["arm-none-eabi-g++", "-std=gnu++14", "-mcpu=cortex-m7", "-mthumb",
                                    "-fno-exceptions", "-fno-rtti", "-Wall", "-Wextra", "-Werror", "-O2",
                                    "-c", str(ROS / "SafetySupervisor.cpp"), "-o", str(Path(directory) / "s.o")],
                                   text=True, capture_output=True, check=False)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
            symbols = subprocess.run(["arm-none-eabi-nm", "-u", str(Path(directory) / "s.o")],
                                     text=True, capture_output=True, check=True).stdout
            # Lock-free 32-bit atomics only: no libatomic helpers, heap or I/O.
            for banned in ("__atomic_", "malloc", "_Znw", "printf", "puts"):
                self.assertNotIn(banned, symbols)


if __name__ == "__main__":
    unittest.main()
