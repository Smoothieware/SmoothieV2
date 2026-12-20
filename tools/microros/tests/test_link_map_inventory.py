"""Link-map RAM inventory: kept objects only, by region (synthetic map)."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from link_map_inventory import inventory  # noqa: E402

LIB = "/x/uros-lib/libmicroros.a"
MAP = f"""\
Discarded input sections
 .bss.dup       0x00000000     0x400 /b/modules/utils/microros/RosTopicPublisher.o
.data           0x24000000      0x300
 .data.table    0x24000000      0x100 {LIB}(libx-types.c.obj)
 .data.name
                0x24000100       0x40 /b/modules/utils/microros/JobCore.o
.bss            0x24000300      0x500
 .bss.dup       0x24000300      0x400 /b/modules/utils/microros/RosMotionService.o
 .bss.main      0x24000700       0x20 /b/Robot.o
.dtcm_bss       0x20000000      0x200
 .dtcm_bss      0x20000000      0x200 /b/modules/utils/microros/RosBoardStack.o
.sram_1_bss     0x30000000      0x100
 .sram_1_bss    0x30000000      0x100 /b/modules/utils/microros/MicroRosModule.o
"""


class InventoryTests(unittest.TestCase):
    def test_discarded_sections_are_not_counted(self):
        result = inventory(MAP.splitlines(), top=10)
        self.assertEqual(result["regions"], {"axi": 0x100 + 0x40 + 0x400 + 0x20, "dtcm": 0x200, "sram_1": 0x100})
        dups = [row for row in result["top"] if row["section"] == ".bss.dup"]
        self.assertEqual([row["size"] for row in dups], [0x400])

    def test_top_is_sorted_and_limited_and_owner_marked(self):
        result = inventory(MAP.splitlines(), top=2)
        self.assertEqual([row["size"] for row in result["top"]], [0x400, 0x200])
        self.assertEqual(result["top"][0]["owner"], "micro-ROS module")
        owners = inventory(MAP.splitlines(), top=10)["owners"]
        self.assertEqual(owners["micro-ROS library"], 0x100)
        self.assertEqual(owners["other"], 0x20)
