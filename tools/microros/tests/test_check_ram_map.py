"""RAM gate on the firmware link map (synthetic map excerpts)."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from check_ram_map import check  # noqa: E402

LIB = "/x/uros-lib/libmicroros.a"
MAP = f"""\
.text           0x08000000    0x1000
 .text.f        0x08000000      0x40 {LIB}(libsmoothie_interfaces__rosidl_generator_c-move__description.c.obj)
.data           0x24000000      0x300
 .data.desc     0x24000000      0x100 {LIB}(libsmoothie_interfaces__rosidl_generator_c-move__description.c.obj)
 .data.smoothie_interfaces__srv__Move_Request__rosidl_typesupport_introspection_c__Move_Request_message_members_
                0x24000100       0x80 {LIB}(libsmoothie_interfaces__rosidl_typesupport_introspection_c-move__type_support.c.obj)
 .data.handle   0x24000180       0x20 {LIB}(libsmoothie_interfaces__rosidl_typesupport_c-move__type_support.cpp.obj)
 .data.x        0x240001a0       0x10 /b/smoothiev2_Prime/src/modules/utils/microros/RosEntities.o
 .data.y        0x240001b0       0x10 /b/smoothiev2_Prime/src/modules/robot/Robot.o
.bss            0x24000300      0x100
 .bss.pool      0x24000300       0x40 {LIB}(librmw_microxrcedds_c.a-rmw_microxrcedds_c.c.obj)
"""
CLEAN = f"""\
.rodata         0x08001000      0x100
 .rodata.desc   0x08001000      0x100 {LIB}(libsmoothie_interfaces__rosidl_generator_c-move__description.c.obj)
.bss            0x24000300      0x100
 .bss.pool      0x24000300       0x40 {LIB}(librmw_microxrcedds_c.a-rmw_microxrcedds_c.c.obj)
 .bss.z         0x24000340       0x20 /b/smoothiev2_Prime/src/modules/utils/microros/RosMemory.o
"""


class RamMapTests(unittest.TestCase):
    def test_metadata_in_ram_is_rejected_by_kind(self):
        result = check(MAP.splitlines())
        self.assertEqual(result["forbidden_bytes"],
                         {"type_description": 0x100, "introspection": 0x80, "typesupport_dispatcher": 0x20})
        self.assertEqual(len(result["errors"]), 3)
        # Mainstream objects are not counted; flash sections are ignored.
        self.assertEqual(result["micro_ros_ram_bytes"], 0x100 + 0x80 + 0x20 + 0x10 + 0x40)

    def test_type_hashes_are_allowed_and_reported(self):
        # rcl copies the 33-byte type hash of every endpoint type; the
        # generator keeps it as a writable static even with descriptions off.
        hashes = f"""\
.data           0x24000000      0x100
 .data.hash.3   0x24000000       0x21 {LIB}(libsmoothie_interfaces__rosidl_generator_c-move__description.c.obj)
 .data.hash.12  0x24000024       0x21 {LIB}(libbuiltin_interfaces__rosidl_generator_c-time__description.c.obj)
 .data.desc     0x24000048       0x10 {LIB}(libsmoothie_interfaces__rosidl_generator_c-move__description.c.obj)
"""
        result = check(hashes.splitlines())
        self.assertEqual(result["type_hash_bytes"], 0x42)
        self.assertEqual(result["forbidden_bytes"]["type_description"], 0x10)
        self.assertEqual(len(result["errors"]), 1)

    def test_clean_map_passes_and_budget_applies(self):
        self.assertEqual(check(CLEAN.splitlines())["errors"], [])
        self.assertEqual(check(CLEAN.splitlines(), max_bytes=0x60)["errors"], [])
        self.assertIn("exceeds budget", check(CLEAN.splitlines(), max_bytes=0x5f)["errors"][0])

    def test_region_caps(self):
        result = check(CLEAN.splitlines(), max_regions={"axi": 0x60, "dtcm": 0})
        self.assertEqual(result["regions"], {"axi": 0x60, "dtcm": 0, "sram_1": 0})
        self.assertEqual(result["errors"], [])
        over = check(CLEAN.splitlines(), max_regions={"axi": 0x5f})["errors"]
        self.assertEqual(len(over), 1)
        self.assertIn("in axi", over[0])
        self.assertIn("unknown region", check(CLEAN.splitlines(), max_regions={"x": 1})["errors"][0])

    def test_library_and_job_table_caps(self):
        text = CLEAN + """\
 .bss._ZN12_GLOBAL__N_18job_listE
                0x24000360       0x30 /b/smoothiev2_Prime/src/modules/utils/microros/MicroRosModule.o
"""
        caps = {"lib_bss": 0x40, "lib_data": 0, "job_tables": 0x30}
        result = check(text.splitlines(), max_groups=caps)
        self.assertEqual(result["groups"], caps)
        self.assertEqual(result["errors"], [])
        for name in ("lib_bss", "job_tables"):
            over = check(text.splitlines(), max_groups={name: caps[name] - 1})["errors"]
            self.assertEqual(len(over), 1)
            self.assertIn(name, over[0])
        self.assertIn("unknown group", check(text.splitlines(), max_groups={"x": 1})["errors"][0])
        # A renamed table must not pass the gate unnoticed.
        self.assertIn("matched nothing", check(CLEAN.splitlines(), max_groups={"job_tables": 1})["errors"][0])


if __name__ == "__main__":
    unittest.main()
