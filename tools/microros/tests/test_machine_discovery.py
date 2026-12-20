"""T03 discovery, admission, boot identity and snapshot cases (native)."""
import os
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[3]
FIRMWARE = ROOT / "Firmware/src"
ROS = FIRMWARE / "modules/utils/microros"
NATIVE = Path(__file__).resolve().parent / "native"
WARNINGS = ["-Wall", "-Wextra", "-Werror"]
M7 = ["arm-none-eabi-g++", "-std=gnu++14", "-mcpu=cortex-m7", "-mthumb", "-mfpu=fpv5-d16",
      "-mfloat-abi=hard", "-fno-exceptions", "-fno-rtti", *WARNINGS, "-c"]
PROGRAMS = {
    "discovery": ["MachineDiscovery.cpp", "ResourceRegistry.cpp"],
    "startup": ["RosAdmission.cpp", "RosConfiguration.cpp", "RosIdentity.cpp"],
}
TEST_SOURCES = {"discovery": "machine_discovery_test.cpp", "startup": "ros_startup_test.cpp"}


class NativeCase(unittest.TestCase):
    built = {}

    @classmethod
    def setUpClass(cls):
        cls.directory = tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"])
        cls.built = {}

    @classmethod
    def tearDownClass(cls):
        cls.directory.cleanup()

    def program(self, name):
        if name not in self.built:
            executable = Path(self.directory.name) / name
            built = subprocess.run(["c++", "-std=c++14", "-pthread", *WARNINGS, "-I", str(ROS),
                                    *[str(ROS / s) for s in PROGRAMS[name]], str(NATIVE / TEST_SOURCES[name]),
                                    "-o", str(executable)], text=True, capture_output=True, check=False)
            self.assertEqual(built.returncode, 0, built.stdout + built.stderr)
            self.built[name] = executable
        return self.built[name]

    def run_case(self, program, case):
        result = subprocess.run([str(self.program(program)), case], text=True, capture_output=True, check=False)
        self.assertEqual(result.returncode, 0, f"{case} failed at check {result.returncode}: {result.stderr}")


class MachineDiscoveryTests(NativeCase):
    def test_registry_empty_machine(self):
        self.run_case("discovery", "registry_empty_machine")

    def test_registry_multi_heater_slave_and_extruder(self):
        self.run_case("discovery", "registry_multi_heater_slave_and_extruder")

    def test_registry_endstops(self):
        self.run_case("discovery", "registry_endstops")

    def test_contract_ids(self):
        self.run_case("discovery", "contract_ids")

    def test_registry_name_collision(self):
        self.run_case("discovery", "registry_name_collision")

    def test_registry_capacity_65(self):
        self.run_case("discovery", "registry_capacity_65")

    def test_every_module_group_is_classified(self):
        groups = set()
        for path in FIRMWARE.rglob("*.cpp"):
            if "microros" in path.parts:
                continue
            groups.update(re.findall(r':\s*Module\("([^"]+)"', path.read_text(errors="replace")))
        source = (ROS / "MachineDiscovery.cpp").read_text()
        table = source.split("// BEGIN GROUP TABLE")[1].split("// END GROUP TABLE")[0]
        classified = set(re.findall(r'^\s*\{"([^"]+)"', table, re.M))
        self.assertTrue(groups, "no Module groups found")
        self.assertEqual(sorted(groups - classified), [], "unclassified Module groups")
        self.assertEqual(sorted(classified - groups), [], "table names groups the firmware does not register")


SAMPLES = ROOT / "ConfigSamples"
MOTOR_KEYS = ["alpha", "beta", "gamma", "delta", "epsilon", "zeta"]
PRIME_VOLTAGES = ["vbat", "vfet", "vmotor", "vref"]  # main.cpp: vref, vbat and the Prime board defaults


def sample_sections(text):
    sections, current = {}, None
    for raw in text.splitlines():
        line = raw.split("#", 1)[0].strip()
        if line.startswith("[") and line.endswith("]"):
            current = sections.setdefault(line[1:-1], {})
        elif current is not None and "=" in line:
            key, value = (part.strip() for part in line.split("=", 1))
            current[key] = value
    return sections


def sample_inventory(text):
    """Independent model of which modules a sample config creates on Prime."""
    s = sample_sections(text)
    rows, tool_ids = [], set()
    for section in ("switch", "temperature switch", "extruder", "temperature control"):
        keys = s.get(section, {})
        names = dict.fromkeys(k.split(".", 1)[0] for k in keys if "." in k)
        for name in names:
            if keys.get(f"{name}.enable") != "true":
                continue
            output = keys.get(f"{name}.output_pin", "nc") != "nc"
            tool_id = int(keys.get(f"{name}.tool_id", "0"))
            if section == "extruder":
                tool_ids.add(tool_id)
            rows.append(f"I\t{section}\t{name}\t{int(output)}\t{tool_id}")
    for section, group in (("kill button", "killbutton"), ("laser", "laser"), ("zprobe", "zprobe")):
        if s.get(section, {}).get("enable") == "true":
            rows.append(f"I\t{group}\t\t0\t0")
    actuator = s.get("actuator", {})
    present = [k for k, name in enumerate(MOTOR_KEYS) if any(key.startswith(name + ".") for key in actuator)]
    for key in present:
        slaved_to = actuator.get(f"{MOTOR_KEYS[key]}.slaved_to", "none")
        if slaved_to != "none":
            rows.append(f"M\t{key}\t{MOTOR_KEYS.index(slaved_to)}\t0")
        else:
            rows.append(f"M\t{key}\t{key}\t{int(key - 3 in tool_ids)}")
    voltages = set(PRIME_VOLTAGES) | set(s.get("voltage monitor", {}))
    rows += [f"V\t{name}" for name in sorted(voltages)]
    return "\n".join(rows) + "\n"


class SampleConfigReconciliationTests(NativeCase):
    """Discovery over inventories derived from shipped sample configs, compared
    with catalogs written by hand from those files (exact names, parents, order,
    paging across more than one 8-record page, no truncation)."""

    def catalog(self, text):
        result = subprocess.run([str(self.program("discovery")), "catalog_stdin"], input=sample_inventory(text),
                                text=True, capture_output=True, check=False)
        self.assertEqual(result.returncode, 0, result.stderr)
        return result.stdout.splitlines()

    def test_config_3d_sample(self):
        self.assertEqual(self.catalog((SAMPLES / "config-3d.ini").read_text()), [
            "axis/x", "axis/y", "axis/z", "extruder/hotend", "input/msc_but",
            "motor/alpha<axis/x", "motor/beta<axis/y", "motor/delta<extruder/hotend", "motor/gamma<axis/z",
            "output/aux", "output/fan", "output/fan2", "output/psu", "rule/hotend",
            "temperature/bed", "temperature/board", "temperature/hotend",
            "voltage/vbat", "voltage/vfet", "voltage/vmotor", "voltage/vref", "count 21"])

    def test_config_cnc_sample(self):
        self.assertEqual(self.catalog((SAMPLES / "config-cnc.ini").read_text()), [
            "axis/x", "axis/y", "axis/z", "input/msc_but",
            "motor/alpha<axis/x", "motor/beta<axis/y", "motor/gamma<axis/z", "output/spindle",
            "temperature/board", "voltage/vbat", "voltage/vfet", "voltage/vmotor", "voltage/vref", "count 13"])

    def test_config_cnc_sample_with_slaved_y(self):
        text = (SAMPLES / "config-cnc.ini").read_text().replace("[actuator]\n", "[actuator]\ndelta.slaved_to = beta\n", 1)
        self.assertEqual(self.catalog(text), [
            "axis/x", "axis/y", "axis/z", "input/msc_but",
            "motor/alpha<axis/x", "motor/beta<axis/y", "motor/delta<axis/y", "motor/gamma<axis/z", "output/spindle",
            "temperature/board", "voltage/vbat", "voltage/vfet", "voltage/vmotor", "voltage/vref", "count 14"])


class StartupTests(NativeCase):
    def test_config_missing_disabled(self):
        self.run_case("startup", "config_missing_disabled")

    def test_config_invalid_no_control(self):
        self.run_case("startup", "config_invalid_no_control")

    def test_config_failure_diagnostics_bootstrap(self):
        self.run_case("startup", "config_failure_diagnostics_bootstrap")

    def test_boot_id_resets_reconnect_and_rng_failure(self):
        self.run_case("startup", "boot_id")

    def test_snapshot_coherent_without_allocation(self):
        self.run_case("startup", "snapshot")


class CortexM7CompileTests(unittest.TestCase):
    def test_t03_sources_compile_for_cortex_m7(self):
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            for source in sorted({s for sources in PROGRAMS.values() for s in sources}):
                built = subprocess.run([*M7, "-I", str(ROS), str(ROS / source), "-o",
                                        str(Path(directory) / (source + ".o"))],
                                       text=True, capture_output=True, check=False)
                self.assertEqual(built.returncode, 0, source + "\n" + built.stdout + built.stderr)


if __name__ == "__main__":
    unittest.main()
