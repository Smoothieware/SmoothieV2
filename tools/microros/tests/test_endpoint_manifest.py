"""Exercise endpoint manifest generation against small independent fixtures."""

import importlib.util
import os
from pathlib import Path
import sys
import tempfile
import unittest


GENERATOR = Path(__file__).resolve().parents[1] / "endpoint_manifest.py"


class EndpointManifestTests(unittest.TestCase):
    def setUp(self):
        self.assertTrue(GENERATOR.is_file(), "endpoint manifest generator is missing")
        spec = importlib.util.spec_from_file_location("endpoint_manifest", GENERATOR)
        self.generator = importlib.util.module_from_spec(spec)
        if str(GENERATOR.parent) not in sys.path:
            sys.path.insert(0, str(GENERATOR.parent))
        spec.loader.exec_module(self.generator)
        self.directory = tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"])
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        (self.root / "srv").mkdir()
        (self.root / "srv/Read.srv").write_text("uint8 request\n---\nbool ok\n", encoding="utf-8")
        self.registry = [{"name": "info", "kind": "service", "type": "smoothie_interfaces/srv/Read",
                          "access": "read", "qos": "reliable"}]

    def test_manifest_contains_schema_digest_and_unverified_payload_limit(self):
        manifest = self.generator.build_manifest(self.registry, self.root)
        entry = manifest["endpoints"][0]
        self.assertEqual(entry["name"], "info")
        self.assertEqual(len(entry["schema_sha256"]), 64)
        self.assertIsNone(entry["max_serialized_bytes"])
        self.assertFalse(manifest["qualified"])

    def test_missing_schema_is_rejected(self):
        self.registry[0]["type"] = "smoothie_interfaces/srv/Missing"
        with self.assertRaisesRegex(ValueError, "Missing"):
            self.generator.build_manifest(self.registry, self.root)

    def test_nested_schema_change_changes_the_closure_digest(self):
        (self.root / "msg").mkdir()
        (self.root / "srv/Read.srv").write_text("uint8 request\n---\nChild result\n", encoding="utf-8")
        child = self.root / "msg/Child.msg"
        child.write_text("uint32 value\n", encoding="utf-8")
        first = self.generator.build_manifest(self.registry, self.root)["endpoints"][0]
        child.write_text("uint64 value\n", encoding="utf-8")
        second = self.generator.build_manifest(self.registry, self.root)["endpoints"][0]
        self.assertIsNotNone(first.get("local_schema_closure_sha256"))
        self.assertNotEqual(first["local_schema_closure_sha256"], second["local_schema_closure_sha256"])

    def test_missing_nested_schema_is_rejected(self):
        (self.root / "srv/Read.srv").write_text("uint8 request\n---\nMissing result\n", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "missing nested schema"):
            self.generator.build_manifest(self.registry, self.root)

    def test_cyclic_nested_schema_is_rejected(self):
        (self.root / "msg").mkdir()
        (self.root / "srv/Read.srv").write_text("uint8 request\n---\nFirst result\n", encoding="utf-8")
        (self.root / "msg/First.msg").write_text("Second child\n", encoding="utf-8")
        (self.root / "msg/Second.msg").write_text("First parent\n", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "cyclic"):
            self.generator.build_manifest(self.registry, self.root)

    def test_nested_external_type_is_reported_as_unresolved(self):
        (self.root / "msg").mkdir()
        (self.root / "srv/Read.srv").write_text("uint8 request\n---\nChild result\n", encoding="utf-8")
        (self.root / "msg/Child.msg").write_text("sensor_msgs/Temperature sample\n", encoding="utf-8")
        manifest = self.generator.build_manifest(self.registry, self.root)
        self.assertEqual(manifest["endpoints"][0]["unresolved_external_types"], ["sensor_msgs/Temperature"])
        self.assertFalse(manifest["qualified"])

    def test_external_transitive_schema_changes_complete_closure_digest(self):
        (self.root / "msg").mkdir()
        (self.root / "srv/Read.srv").write_text("uint8 request\n---\nsensor_msgs/Temperature result\n")
        sensor = self.root / "external/sensor_msgs/msg"
        builtin = self.root / "external/builtin_interfaces/msg"
        sensor.mkdir(parents=True)
        builtin.mkdir(parents=True)
        (sensor / "Temperature.msg").write_text("builtin_interfaces/Time stamp\nfloat64 value\n")
        stamp = builtin / "Time.msg"
        stamp.write_text("int32 sec\nuint32 nanosec\n")
        roots = {"sensor_msgs": sensor.parent, "builtin_interfaces": builtin.parent}
        first = self.generator.build_manifest(self.registry, self.root, external_roots=roots)["endpoints"][0]
        self.assertEqual(first["unresolved_external_types"], [])
        self.assertEqual(len(first["schema_closure_sha256"]), 64)
        stamp.write_text("int64 sec\nuint32 nanosec\n")
        second = self.generator.build_manifest(self.registry, self.root, external_roots=roots)["endpoints"][0]
        self.assertNotEqual(first["schema_closure_sha256"], second["schema_closure_sha256"])

    def test_missing_external_transitive_schema_stays_unresolved(self):
        (self.root / "srv/Read.srv").write_text("uint8 request\n---\nsensor_msgs/Temperature result\n")
        sensor = self.root / "external/sensor_msgs/msg"
        sensor.mkdir(parents=True)
        (sensor / "Temperature.msg").write_text("builtin_interfaces/Time stamp\n")
        entry = self.generator.build_manifest(self.registry, self.root,
                                               external_roots={"sensor_msgs": sensor.parent})["endpoints"][0]
        self.assertEqual(entry["unresolved_external_types"], ["builtin_interfaces/Time"])
        self.assertIsNone(entry["schema_closure_sha256"])

    def test_action_digests_follow_nested_messages_and_require_full_set(self):
        actions = self.root / "action"
        actions.mkdir()
        (self.root / "msg").mkdir()
        for typename in ("Move", "Home", "HeaterWait", "HeaterAutotune", "Probe", "Level", "RunJob", "SelectTool"):
            (actions / f"{typename}.action").write_text("Child goal\n---\nbool result\n---\nbool feedback\n")
        child = self.root / "msg/Child.msg"
        child.write_text("uint32 value\n")
        first = self.generator.build_action_manifest(self.root, {})
        self.assertEqual(len(first), 8)
        self.assertTrue(all(item["schema_closure_sha256"] for item in first))
        child.write_text("uint64 value\n")
        second = self.generator.build_action_manifest(self.root, {})
        self.assertTrue(all(a["schema_closure_sha256"] != b["schema_closure_sha256"]
                            for a, b in zip(first, second)))
        (actions / "Move.action").unlink()
        with self.assertRaisesRegex(ValueError, "Move"):
            self.generator.build_action_manifest(self.root, {})

    def test_duplicate_endpoint_name_is_rejected(self):
        self.registry.append(dict(self.registry[0]))
        with self.assertRaisesRegex(ValueError, "duplicate"):
            self.generator.build_manifest(self.registry, self.root)

    def test_profile_rejects_a_missing_planned_endpoint(self):
        errors = self.generator.validate_profile(self.registry)
        self.assertTrue(any("capabilities" in error for error in errors))

    def test_profile_rejects_wrong_access_for_read_only_service(self):
        self.registry[0]["access"] = "mutate"
        errors = self.generator.validate_profile(self.registry)
        self.assertTrue(any("info" in error and "access" in error for error in errors))

    def test_profile_rejects_unreliable_service_and_wrong_topic_depth(self):
        registry = [
            {"name": "info", "kind": "service", "type": "smoothie_interfaces/srv/GetInfo",
             "access": "read", "qos": "best_effort", "durability": "volatile", "depth": None, "rate_hz": None},
            {"name": "operations/events", "kind": "publisher", "type": "smoothie_interfaces/msg/OperationEvent",
             "access": "observe", "qos": "reliable", "durability": "volatile", "depth": 1, "rate_hz": None},
        ]
        errors = self.generator.validate_profile(registry)
        self.assertTrue(any("info" in error and "qos" in error for error in errors))
        self.assertTrue(any("operations/events" in error and "depth" in error for error in errors))
