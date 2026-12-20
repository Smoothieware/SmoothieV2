"""T18 heap headroom: the large micro-ROS buffers live outside AXI SRAM, whose
remainder after .data/.bss is the whole newlib/FreeRTOS heap. The sections are
NOLOAD and zeroed by SystemInit (Hal/src/system_stm32h7xx.c) before constructors,
so only zero-image objects may be placed there."""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[3] / "Firmware"
ROS = ROOT / "src/modules/utils/microros"

PLACED = {  # declaration fragment -> section
    (ROS / "MicroRosModule.cpp", "unsigned char arena[arena_bytes]"): ".sram_1_bss",
    (ROS / "MicroRosModule.cpp", "OperationTracker tracker"): ".sram_1_bss",
    (ROS / "MicroRosModule.cpp", "static MicroRosModule module"): ".dtcm_bss",
    (ROS / "MicroRosModule.cpp", "static RosMemory memory "): ".dtcm_bss",
    (ROS / "RosBoardStack.cpp", "unsigned char reply_buffer[shared_buffer_bytes]"): ".dtcm_bss",
}


class MemoryPlacementTests(unittest.TestCase):
    def test_large_buffers_leave_axi_sram(self):
        for (path, fragment), section in PLACED.items():
            line = next((l for l in path.read_text().splitlines() if fragment in l), "")
            self.assertIn(f'section("{section}")', line, f"{path.name}: {fragment}")

    def test_arena_and_segment_table_sized_from_measured_peak(self):
        # Live Agent graph check (check_context_agent.py --graph --wait-set,
        # ni-vm job 4da01986b01648bebb4fd19428a58519, 2026-11-20; 64 KB test
        # arena, production segment table): 26 services, 13 publishers and
        # the wait set peak at 11,688 arena bytes and 79 segments. Keep at
        # least 1.5x bytes and 2x segments for traffic the fixture lacks.
        peak_bytes, peak_segments = 11688, 79
        module = (ROS / "MicroRosModule.cpp").read_text()
        arena = int(re.search(r"constexpr size_t arena_bytes = (\d+) \* 1024;", module).group(1)) * 1024
        segments = int(re.search(r"max_segments = (\d+);", (ROS / "RosMemory.h").read_text()).group(1))
        self.assertGreaterEqual(arena, peak_bytes * 3 // 2)
        self.assertLessEqual(arena, 18 * 1024)
        self.assertGreaterEqual(segments, 2 * peak_segments)
        self.assertLessEqual(segments, 160)

    def test_sections_are_zeroed_at_startup(self):
        system = (ROOT / "Hal/src/system_stm32h7xx.c").read_text()
        self.assertIn("memset(&__sram_1_start, 0", system)
        self.assertIn("memset(&__dtcm_bss_start, 0", system)
        self.assertRegex(system, r"RCC->AHB2ENR \|= \(RCC_AHB2ENR_D2SRAM1EN")

    def test_placed_objects_have_no_static_initializer(self):
        for (path, fragment), _ in PLACED.items():
            line = next(l for l in path.read_text().splitlines() if fragment in l)
            self.assertIsNone(re.search(r"\]\s*=|\btracker\s*\{|=\s*\{", line), line)


if __name__ == "__main__":
    unittest.main()
