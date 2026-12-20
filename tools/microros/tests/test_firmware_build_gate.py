"""Check the actual Rake source selection for the default and opt-in micro-ROS builds."""

import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


RAKEFILE = Path(__file__).resolve().parents[3] / "Firmware/Rakefile"


class FirmwareBuildGateTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"])
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name) / "Firmware"
        self.root.mkdir()
        shutil.copyfile(RAKEFILE, self.root / "Rakefile")
        (self.root / "src/modules/utils/microros").mkdir(parents=True)
        (self.root / "Hal/usb/USBDevice/Class/CDC").mkdir(parents=True)
        (self.root / "Hal/usb/USBDevice/Class/CDC/usbd_cdc.c").write_text("/* fixture */\n")
        (self.root / "Hal/network/portable/BufferManagement").mkdir(parents=True)
        (self.root / "Hal/network/portable/BufferManagement/BufferAllocation_1.c").write_text("/* fixture */\n")
        (self.root / "TestUnits").mkdir()
        (self.root / "TestUnits/main.cpp").write_text("int main() { return 0; }\n")
        (self.root.parent / "flashloader").mkdir(exist_ok=True)
        (self.root.parent / "flashloader/Rakefile").write_text("task :default\n")
        (self.root / "src/main.cpp").write_text("int main() { return 0; }\n")
        (self.root / "src/modules/utils/microros/ros_probe.cpp").write_text("int ros_probe;\n")
        (self.root / "src/modules/utils/microros/MachineDiscovery.cpp").write_text("int discovery;\n")
        (self.root / "src/modules/utils/microros/RosEntities.cpp").write_text("int entities;\n")
        (self.root.parent / "tools/microros").mkdir(parents=True)
        (self.root / "src/modules/utils/microros/RosBoardStack.cpp").write_text("int stack;\n")
        for name in ("render_entity_table.py", "endpoint_manifest.py", "render_service_storage.py",
                     "render_service_replies.py", "check_contract.py"):
            (self.root.parent / "tools/microros" / name).write_text("# fixture\n")
        (self.root / "TestUnits/TEST_microros_contracts.cpp").write_text("int contracts;\n")
        (self.root / "TestUnits/TEST_microros_startup.cpp").write_text("int startup;\n")
        (self.root / "TestUnits/TEST_plain.cpp").write_text("int plain;\n")
        self.library = self.root.parent / "uros-lib"
        (self.library / "include/rcl").mkdir(parents=True)
        (self.library / "libmicroros.a").write_bytes(b"!<arch>\nfixture\n")
        self.library_sha256 = hashlib.sha256((self.library / "libmicroros.a").read_bytes()).hexdigest()
        self.write_profile(self.library_sha256)

    def write_profile(self, sha256):
        (self.root.parent / "microros").mkdir(exist_ok=True)
        (self.root.parent / "microros/build-profile.json").write_text(
            json.dumps({"library": {"archive_sha256": sha256}}))

    def rake(self, feature=None, testing=False, test=None, library=None):
        env = os.environ.copy()
        env.pop("MICROROS", None)
        compiler = shutil.which("arm-none-eabi-gcc")
        self.assertIsNotNone(compiler, "the remote ARM compiler must be on PATH")
        env["ARMTOOLS"] = str(Path(compiler).parent)
        for name in ("testing", "test", "MICROROS_LIB"):
            env.pop(name, None)
        if test is not None:
            env["test"] = test
        if library is not None:
            env["MICROROS_LIB"] = str(library)
        if testing:
            env["testing"] = "1"
        if feature is not None:
            env["MICROROS"] = feature
        return subprocess.run(["rake", "-n", "build"], cwd=self.root, env=env,
                              text=True, capture_output=True, check=False)

    def test_default_build_excludes_microros_sources(self):
        result = self.rake()
        self.assertEqual(0, result.returncode, result.stdout + result.stderr)
        self.assertIn("src/main.cpp", result.stdout + result.stderr)
        self.assertNotIn("ros_probe", result.stdout + result.stderr)

    def test_microros_firmware_builds_ros_folder_and_entity_table(self):
        result = self.rake("1", library=self.library)
        output = result.stdout + result.stderr
        self.assertEqual(0, result.returncode, output)
        self.assertIn("utils/microros/MachineDiscovery.o", output)
        self.assertIn("Execute (dry run) smoothiev2_Prime/generated/RosEndpointTable.inc", output)
        for generated in ("RosServiceStorage.inc", "RosServiceReplies.inc"):
            self.assertLess(output.index(f"Execute (dry run) smoothiev2_Prime/generated/{generated}"),
                            output.index("Execute (dry run) smoothiev2_Prime/src/modules/utils/microros/RosBoardStack.o"))
        self.assertNotIn("TEST_microros", output)

    def test_microros_test_build_requires_library(self):
        result = self.rake("1", testing=True, test="microros_contracts")
        self.assertNotEqual(0, result.returncode)
        self.assertIn("MICROROS_LIB", result.stdout + result.stderr)

    def test_microros_library_hash_mismatch_is_refused(self):
        self.write_profile("0" * 64)
        result = self.rake("1", testing=True, test="microros_contracts", library=self.library)
        self.assertNotEqual(0, result.returncode)
        self.assertIn("SHA-256", result.stdout + result.stderr)

    def test_microros_test_build_selects_contract_test_and_library(self):
        result = self.rake("1", testing=True, test="microros_contracts", library=self.library)
        output = result.stdout + result.stderr
        self.assertEqual(0, result.returncode, output)
        self.assertIn("ros_probe", output)  # micro-ROS test builds compile the ROS folder
        self.assertIn("TEST_microros_contracts", output)
        self.assertIn("micro-ROS library " + self.library_sha256, output)

    def test_microros_test_build_adds_ros_folder_and_renders_entity_table(self):
        result = self.rake("1", testing=True, test="microros_startup", library=self.library)
        output = result.stdout + result.stderr
        self.assertEqual(0, result.returncode, output)
        self.assertIn("utils/microros/MachineDiscovery.cpp", output)
        self.assertIn("ros_probe", output)
        self.assertIn("Execute (dry run) smoothiev2_Prime/generated/RosEndpointTable.inc", output)
        self.assertLess(output.index("RosEndpointTable.inc"), output.index("Execute (dry run) smoothiev2_Prime/src/modules/utils/microros/RosEntities.o"))
        plain = self.rake(testing=True, test="plain")
        self.assertNotIn("MachineDiscovery", plain.stdout + plain.stderr)
        self.assertNotIn("RosEndpointTable", plain.stdout + plain.stderr)

    def test_all_tests_build_without_feature_skips_microros_test(self):
        result = self.rake(None, testing=True)
        output = result.stdout + result.stderr
        self.assertEqual(0, result.returncode, output)
        self.assertIn("TEST_plain", output)
        self.assertNotIn("TEST_microros_contracts", output)
        self.assertNotIn("ros_probe", output)

    def test_existing_unit_test_build_still_selects_its_main(self):
        result = self.rake("0", testing=True)
        self.assertEqual(0, result.returncode, result.stdout + result.stderr)
        self.assertIn("TestUnits/main.cpp", result.stdout + result.stderr)
        self.assertNotIn("ros_probe", result.stdout + result.stderr)


if __name__ == "__main__":
    unittest.main()
