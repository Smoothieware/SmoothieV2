"""Check that interface validation catches missing types and unbounded data."""

import importlib.util
import os
from pathlib import Path
import tempfile
import unittest


CHECKER = Path(__file__).resolve().parents[1] / "check_contract.py"


class ContractValidationTests(unittest.TestCase):
    def setUp(self):
        self.assertTrue(CHECKER.is_file(), "contract checker is missing")
        spec = importlib.util.spec_from_file_location("check_contract", CHECKER)
        self.checker = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.checker)
        self.directory = tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"])
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        (self.root / "msg").mkdir()
        (self.root / "srv").mkdir()
        (self.root / "msg/Item.msg").write_text("string<=32 name\n", encoding="utf-8")
        (self.root / "srv/Read.srv").write_text("uint16 cursor\n---\nItem[<=8] items\n", encoding="utf-8")

    def test_bounded_referenced_types_are_accepted(self):
        self.assertEqual(self.checker.check_interfaces(self.root), [])

    def test_unbounded_string_and_sequence_are_rejected(self):
        (self.root / "msg/Item.msg").write_text("string name\nuint8[] bytes\n", encoding="utf-8")
        errors = self.checker.check_interfaces(self.root)
        self.assertTrue(any("unbounded" in error and "name" in error for error in errors))
        self.assertTrue(any("unbounded" in error and "bytes" in error for error in errors))

    def test_missing_local_type_is_rejected(self):
        (self.root / "srv/Read.srv").write_text("Missing item\n---\nbool ok\n", encoding="utf-8")
        self.assertTrue(any("Missing" in error for error in self.checker.check_interfaces(self.root)))

    def test_missing_service_separator_is_rejected(self):
        (self.root / "srv/Read.srv").write_text("uint16 cursor\nbool ok\n", encoding="utf-8")
        self.assertTrue(any("separator" in error for error in self.checker.check_interfaces(self.root)))

    def test_malformed_sequence_bound_is_reported_without_crashing(self):
        (self.root / "msg/Item.msg").write_text("uint8[<=] bytes\n", encoding="utf-8")
        self.assertTrue(self.checker.check_interfaces(self.root))

    def test_string_bound_on_numeric_field_is_rejected(self):
        (self.root / "msg/Item.msg").write_text("uint32<=8 value\n", encoding="utf-8")
        self.assertTrue(self.checker.check_interfaces(self.root))

    def test_action_sections_and_bounds_are_checked(self):
        (self.root / "action").mkdir()
        (self.root / "action/Run.action").write_text(
            "string goal\n---\nMissing result\n", encoding="utf-8")
        errors = self.checker.check_interfaces(self.root)
        self.assertTrue(any("separator" in error for error in errors))
        self.assertTrue(any("unbounded" in error and "goal" in error for error in errors))
        self.assertTrue(any("Missing" in error for error in errors))


if __name__ == "__main__":
    unittest.main()
