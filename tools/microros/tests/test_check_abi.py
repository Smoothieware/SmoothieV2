"""Check that one incompatible archive member cannot hide in a large library."""

import importlib.util
import inspect
from pathlib import Path
import unittest


MODULE = Path(__file__).resolve().parents[1] / "check_abi.py"


class AbiTests(unittest.TestCase):
    def test_entity_capacity_rejects_undersized_service_pool(self):
        spec = importlib.util.spec_from_file_location("check_abi", MODULE)
        checker = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(checker)
        self.assertTrue(hasattr(checker, "check_entity_capacity"))
        macros = "#define RMW_UXRCE_MAX_SERVICES 1\n#define RMW_UXRCE_MAX_PUBLISHERS 1\n"
        endpoints = [{"name": "one", "kind": "service"}, {"name": "two", "kind": "service"}]
        self.assertTrue(any("RMW_UXRCE_MAX_SERVICES" in error
                            for error in checker.check_entity_capacity(macros, endpoints)))

    def test_entity_capacity_rejects_missing_or_nonliteral_values(self):
        spec = importlib.util.spec_from_file_location("check_abi", MODULE)
        checker = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(checker)
        self.assertTrue(hasattr(checker, "check_entity_capacity"))
        endpoints = [{"name": "state", "kind": "publisher"}]
        errors = checker.check_entity_capacity("#define RMW_UXRCE_MAX_PUBLISHERS UNKNOWN\n", endpoints)
        self.assertTrue(any("RMW_UXRCE_MAX_PUBLISHERS" in error for error in errors))
        self.assertTrue(any("RMW_UXRCE_MAX_SERVICES" in error for error in errors))

    def test_entity_capacity_accepts_matching_counts(self):
        spec = importlib.util.spec_from_file_location("check_abi", MODULE)
        checker = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(checker)
        self.assertTrue(hasattr(checker, "check_entity_capacity"))
        macros = "#define RMW_UXRCE_MAX_SERVICES 1\n#define RMW_UXRCE_MAX_PUBLISHERS 1\n"
        endpoints = [{"name": "one", "kind": "service"}, {"name": "state", "kind": "publisher"}]
        self.assertEqual([], checker.check_entity_capacity(macros, endpoints))

    def test_empty_reports_are_rejected(self):
        spec = importlib.util.spec_from_file_location("check_abi", MODULE)
        checker = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(checker)
        errors = checker.check_archive_attributes("", [])
        self.assertTrue(any("no members" in error for error in errors))
        self.assertTrue(any("member list is empty" in error for error in errors))

    def test_member_absent_from_readelf_output_is_rejected(self):
        self.assertTrue(MODULE.is_file())
        spec = importlib.util.spec_from_file_location("check_abi", MODULE)
        checker = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(checker)
        attributes = """File: lib.a(good.o)
  Tag_CPU_arch: v7E-M
  Tag_FP_arch: FPv5/FP-D16 for ARMv8
  Tag_ABI_VFP_args: VFP registers
  Tag_ABI_enum_size: small
"""
        self.assertIn("members", inspect.signature(checker.check_archive_attributes).parameters)
        errors = checker.check_archive_attributes(attributes, ["good.o", "missing.o"])
        self.assertTrue(any("missing.o" in error for error in errors))

    def test_one_soft_float_member_is_rejected(self):
        self.assertTrue(MODULE.is_file(), "ABI checker is missing")
        spec = importlib.util.spec_from_file_location("check_abi", MODULE)
        checker = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(checker)
        attributes = """File: lib.a(good.o)
  Tag_CPU_arch: v7E-M
  Tag_FP_arch: FPv5/FP-D16 for ARMv8
  Tag_ABI_VFP_args: VFP registers
  Tag_ABI_enum_size: small
File: lib.a(soft.o)
  Tag_CPU_arch: v7E-M
  Tag_FP_arch: FPv5/FP-D16 for ARMv8
  Tag_ABI_enum_size: small
"""
        errors = checker.check_archive_attributes(attributes, ["good.o", "soft.o"])
        self.assertTrue(any("soft.o" in error and "Tag_ABI_VFP_args" in error for error in errors))


if __name__ == "__main__":
    unittest.main()
