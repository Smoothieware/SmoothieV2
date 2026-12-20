"""The checked-in build profile satisfies its schema and matches the library inputs."""

import hashlib
import json
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[3]


def check(value, schema, path="profile"):
    """Minimal validator for the keywords the profile schema uses."""
    errors = []
    if "const" in schema and value != schema["const"]:
        errors.append(f"{path}: expected {schema['const']!r}")
    if "enum" in schema and value not in schema["enum"]:
        errors.append(f"{path}: not one of {schema['enum']}")
    kind = schema.get("type")
    if kind == "object":
        if not isinstance(value, dict):
            return errors + [f"{path}: not an object"]
        errors += [f"{path}.{k}: missing" for k in schema.get("required", []) if k not in value]
        properties = schema.get("properties", {})
        if schema.get("additionalProperties") is False:
            errors += [f"{path}.{k}: not allowed" for k in value if k not in properties]
        for key, sub in properties.items():
            if key in value:
                errors += check(value[key], sub, f"{path}.{key}")
    elif kind == "string":
        if not isinstance(value, str):
            return errors + [f"{path}: not a string"]
        if "pattern" in schema and not re.search(schema["pattern"], value):
            errors.append(f"{path}: does not match {schema['pattern']}")
        if len(value) < schema.get("minLength", 0):
            errors.append(f"{path}: too short")
    elif kind == "integer":
        if not isinstance(value, int) or isinstance(value, bool) or value < schema.get("minimum", value):
            errors.append(f"{path}: not an integer >= {schema.get('minimum')}")
    elif kind == "array":
        if not isinstance(value, list) or len(value) < schema.get("minItems", 0):
            return errors + [f"{path}: not a long enough array"]
        if schema.get("uniqueItems") and len(set(map(json.dumps, value))) != len(value):
            errors.append(f"{path}: duplicate items")
        for index, item in enumerate(value):
            errors += check(item, schema.get("items", {}), f"{path}[{index}]")
    return errors


class BuildProfileTests(unittest.TestCase):
    def setUp(self):
        self.schema = json.loads((ROOT / "microros/build-profile.schema.json").read_text())
        self.profile = json.loads((ROOT / "microros/build-profile.json").read_text())

    def test_validator_rejects_a_broken_profile(self):
        broken = dict(self.profile, board="Nucleo", library={"archive_sha256": "x"})
        errors = check(broken, self.schema)
        self.assertTrue(any("board" in e for e in errors))
        self.assertTrue(any("library.optimization" in e for e in errors))
        self.assertTrue(any("library.archive_sha256" in e for e in errors))

    def test_profile_matches_schema(self):
        self.assertEqual(check(self.profile, self.schema), [])

    def test_profile_matches_frozen_interface_and_lock(self):
        manifest = (ROOT / "microros/endpoint-manifest.json").read_bytes()
        self.assertEqual(self.profile["interface_digest"], hashlib.sha256(manifest).hexdigest())
        lock = json.loads((ROOT / "microros/sources.lock.yaml").read_text())
        self.assertEqual(self.profile["library"]["source_archive_sha256"], lock["historical_archive_sha256"])
        self.assertEqual(self.profile["compiler"]["archive_sha256"], lock["toolchain"]["archive_sha256"])

    def test_profile_limits_match_library_configuration(self):
        meta = (ROOT / "microros/colcon.meta").read_text()
        self.assertIn(f"-DUCLIENT_CUSTOM_TRANSPORT_MTU={self.profile['limits']['mtu']}", meta)
        self.assertIn(f"-DRMW_UXRCE_MAX_SERVICES={self.profile['limits']['services']}", meta)
        self.assertIn(f"-DRMW_UXRCE_MAX_PUBLISHERS={self.profile['limits']['publishers']}", meta)
        self.assertIn(f"-DRMW_UXRCE_STREAM_HISTORY_OUTPUT={self.profile['limits']['history']}", meta)

    def test_pools_sized_to_the_endpoints(self):
        # RAM: 26 services and 13 publishers; requests fit two input
        # fragments, so the input history (and each static input buffer) is 2.
        meta = (ROOT / "microros/colcon.meta").read_text()
        self.assertEqual(self.profile["limits"]["services"], 26)
        self.assertEqual(self.profile["limits"]["publishers"], 13)
        self.assertIn("-DRMW_UXRCE_STREAM_HISTORY_INPUT=2", meta)
        header = (ROOT / "Firmware/src/modules/utils/microros/RosBoardStack.h").read_text()
        self.assertIn(f"max_services = {self.profile['limits']['services']};", header)

    def test_request_pool_covers_concurrent_readers(self):
        # Board run 2026-11-26: with 4 shared input buffers (2 reserved for
        # Control) and depth 1, concurrent reads were silently dropped. Five
        # buffers leave three for other services, each holding up to three.
        meta = (ROOT / "microros/colcon.meta").read_text()
        self.assertIn('"-DRMW_UXRCE_MAX_HISTORY=5"', meta)
        folder = ROOT / "Firmware/src/modules/utils/microros"
        self.assertIn("request_input_depth = RMW_UXRCE_MAX_HISTORY - control_input_depth",
                      (folder / "RosEntities.h").read_text())
        self.assertIn("control ? control_input_depth : request_input_depth",
                      (folder / "RosEntities.cpp").read_text())
        self.assertIn("take < RosEntities::request_input_depth",
                      (folder / "RosBoardStack.cpp").read_text())

    def test_type_descriptions_are_not_generated(self):
        # RAM: rosidl emits writable type descriptions and raw sources
        # (about 130 KB); micro-ROS rcl never reads them.
        job = (ROOT / "tools/microros/jobs/library-gcc10.sh").read_text()
        self.assertIn("-DROSIDL_GENERATOR_C_DISABLE_TYPE_DESCRIPTION_CODEGEN=ON", job.split("mcu_ws build", 1)[1])


if __name__ == "__main__":
    unittest.main()
