"""Measured codec sizes and transport budgets in the endpoint manifest."""

import importlib.util
import os
from pathlib import Path
import sys
import tempfile
import unittest


GENERATOR = Path(__file__).resolve().parents[1] / "endpoint_manifest.py"


class ManifestSizeTests(unittest.TestCase):
    def setUp(self):
        spec = importlib.util.spec_from_file_location("endpoint_manifest", GENERATOR)
        self.generator = importlib.util.module_from_spec(spec)
        if str(GENERATOR.parent) not in sys.path:
            sys.path.insert(0, str(GENERATOR.parent))
        spec.loader.exec_module(self.generator)
        self.directory = tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"])
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        (self.root / "srv").mkdir()
        (self.root / "msg").mkdir()
        (self.root / "srv/Read.srv").write_text("uint8 request\n---\nbool ok\n")
        (self.root / "msg/Item.msg").write_text("uint32 value\n")
        (self.root / "msg/ItemArray.msg").write_text(
            "uint16 page_index\nuint16 page_count\nItem[<=8] entries\n")
        (self.root / "msg/Big.msg").write_text("uint32 value\n")
        self.registry = [
            {"name": "info", "kind": "service", "type": "smoothie_interfaces/srv/Read",
             "access": "read", "qos": "reliable"},
            {"name": "items", "kind": "publisher", "type": "smoothie_interfaces/msg/ItemArray",
             "access": "observe", "qos": "best_effort"},
        ]
        self.sizes = {"Read_Request": 40, "Read_Response": 3000, "Item": 300, "ItemArray": 2410}

    def build(self, sizes, registry=None):
        return self.generator.build_manifest(registry or self.registry, self.root, codec_sizes=sizes)

    def test_sizes_fill_service_and_publisher_entries(self):
        manifest = self.build(self.sizes)
        entries = {entry["name"]: entry for entry in manifest["endpoints"]}
        self.assertEqual(entries["info"]["max_request_bytes"], 40)
        self.assertEqual(entries["info"]["max_response_bytes"], 3000)
        self.assertEqual(entries["info"]["max_serialized_bytes"], 3000)
        self.assertEqual(entries["items"]["max_serialized_bytes"], 2410)

    def test_paged_best_effort_records_single_entry_page(self):
        entry = {e["name"]: e for e in self.build(self.sizes)["endpoints"]}["items"]
        self.assertEqual(entry["paging"], {"element": "Item", "capacity": 8,
                                           "max_single_entry_page_bytes": 2410 - 7 * 300})

    def test_missing_codec_size_is_rejected(self):
        del self.sizes["Read_Response"]
        with self.assertRaisesRegex(ValueError, "Read_Response"):
            self.build(self.sizes)

    def test_unpaged_best_effort_over_budget_is_rejected(self):
        registry = [dict(self.registry[1], name="big", type="smoothie_interfaces/msg/Big")]
        with self.assertRaisesRegex(ValueError, "big.*budget"):
            self.build({"Big": 1001}, registry)

    def test_paged_entry_that_cannot_fit_one_page_is_rejected(self):
        self.sizes["Item"] = 990
        self.sizes["ItemArray"] = 8 * 990 + 20
        with self.assertRaisesRegex(ValueError, "items.*single entry"):
            self.build(self.sizes)

    def test_request_over_reliable_input_capacity_is_rejected(self):
        self.sizes["Read_Request"] = self.generator.RELIABLE_REQUEST_BUDGET + 1
        with self.assertRaisesRegex(ValueError, "info.*request"):
            self.build(self.sizes)

    def test_qualified_requires_sizes_and_resolved_closure(self):
        self.assertFalse(self.build(self.sizes)["qualified"])  # no external roots given
        manifest = self.generator.build_manifest(self.registry, self.root, external_roots={},
                                                 codec_sizes=self.sizes)
        self.assertTrue(manifest["qualified"])
        self.assertFalse(self.generator.build_manifest(self.registry, self.root,
                                                       external_roots={})["qualified"])

    def test_codec_size_loader_ignores_records_without_sizes(self):
        log = self.root / "codec.jsonl"
        log.write_text("\n".join([
            "not json",
            '{"type":"progress","message_type":"Item"}',
            '{"type":"result","message_type":"string_sequence_validation","validation_cases":7}',
            '{"type":"result","message_type":"Item","maximum_fixture_bytes":300}',
            '{"type":"result","message_type":"Item","maximum_fixture_bytes":300}',
        ]) + "\n")
        self.assertEqual(self.generator.load_codec_sizes(log), {"Item": 300})

    def test_codec_size_loader_rejects_conflicts_and_bad_values(self):
        log = self.root / "codec.jsonl"
        log.write_text('{"type":"result","message_type":"Item","maximum_fixture_bytes":300}\n'
                       '{"type":"result","message_type":"Item","maximum_fixture_bytes":301}\n')
        with self.assertRaisesRegex(ValueError, "conflicting"):
            self.generator.load_codec_sizes(log)
        log.write_text('{"type":"result","message_type":"Item","maximum_fixture_bytes":"300"}\n')
        with self.assertRaisesRegex(ValueError, "invalid"):
            self.generator.load_codec_sizes(log)


if __name__ == "__main__":
    unittest.main()
