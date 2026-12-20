"""T13 local jobs and configuration repository: native cores, storage faults, wiring."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
SRC = ROOT / "Firmware/src"
ROS = SRC / "modules/utils/microros"
NATIVE = Path(__file__).parent / "native"


def build_and_run(test, name, sources, includes):
    with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
        executable = Path(directory) / name
        flags = []
        for include in includes:
            flags += ["-I", str(include)]
        build = subprocess.run(["c++", "-std=c++14", "-Wall", "-Wextra", "-Werror", *flags,
                                *map(str, sources), "-o", str(executable)],
                               text=True, capture_output=True, check=False)
        test.assertEqual(build.returncode, 0, build.stdout + build.stderr)
        result = subprocess.run([str(executable)], text=True, capture_output=True, check=False)
        print(result.stdout.strip())
        test.assertEqual(result.returncode, 0, result.stdout + result.stderr)


def cortex_m7(test, source, includes):
    with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
        obj = Path(directory) / "m.o"
        flags = []
        for include in includes:
            flags += ["-I", str(include)]
        built = subprocess.run(["arm-none-eabi-g++", "-std=gnu++14", "-mcpu=cortex-m7", "-mthumb",
                                "-mfpu=fpv5-d16", "-mfloat-abi=hard", "-fno-exceptions", "-fno-rtti",
                                "-Wall", "-Wextra", "-Werror", "-O2", *flags, "-c", str(source),
                                "-o", str(obj)], text=True, capture_output=True, check=False)
        test.assertEqual(built.returncode, 0, built.stdout + built.stderr)
        return subprocess.run(["arm-none-eabi-nm", "-u", str(obj)], text=True, capture_output=True,
                              check=True).stdout


class JobCoreTests(unittest.TestCase):
    def test_cases(self):
        build_and_run(self, "job-core", [NATIVE / "job_core_test.cpp", ROS / "JobCore.cpp"], [ROS])

    def test_core_compiles_for_cortex_m7_without_heap(self):
        symbols = cortex_m7(self, ROS / "JobCore.cpp", [ROS])
        for banned in ("malloc", "_Znw", "printf", "puts"):
            self.assertFalse(banned in symbols, banned)


class SettingsRepositoryTests(unittest.TestCase):
    def test_storage_fixtures_and_fault_injection(self):
        build_and_run(self, "settings", [NATIVE / "settings_repository_test.cpp", ROS / "SettingsRepository.cpp",
                                         SRC / "ConfigReader.cpp", SRC / "ConfigWriter.cpp",
                                         SRC / "libs/StringUtils.cpp"], [ROS, SRC, SRC / "libs"])

    def test_repository_compiles_for_cortex_m7(self):
        cortex_m7(self, ROS / "SettingsRepository.cpp", [ROS, SRC, SRC / "libs"])

    def test_no_pin_clock_or_phy_setting(self):
        text = (ROS / "SettingsRepository.cpp").read_text()
        for forbidden in ("_pin", "clock", "phy", "ip_address", "\"network\""):
            self.assertFalse(forbidden in text, forbidden)


class JobSettingsWiringTests(unittest.TestCase):
    def test_player_is_driven_not_duplicated(self):
        binding = (ROS / "JobBinding.cpp").read_text()
        self.assertIn("friend class JobBinding;", (SRC / "modules/utils/player/Player.h").read_text())
        for player_call in ("play_command", "suspend_command", "resume_command", "abort_command"):
            self.assertIn(player_call, binding)
        for duplicate in ("fgets", "fread", "send_message_queue"):
            self.assertFalse(duplicate in binding, duplicate)

    def test_boot_recovery_runs_before_config_is_read(self):
        main = (SRC / "main.cpp").read_text()
        recover = main.find("microros_hooks::recover_configuration()")
        self.assertGreater(recover, 0)
        self.assertLess(recover, main.find("fs.open(\"/sd/config.ini\", std::fstream::in);"))

    def test_services_and_topic_are_wired(self):
        service = (ROS / "RosMotionService.cpp").read_text()
        for name in ("ros_service_JobControl", "ros_service_ListJobs", "ros_service_GetSetting",
                     "ros_service_SetSetting", "ros_service_SaveSettings"):
            self.assertIn("set_service_handler(" + name, service)
        self.assertIn("ros_publisher_jobs_state", (ROS / "RosTopicPublisher.cpp").read_text())


if __name__ == "__main__":
    unittest.main()
