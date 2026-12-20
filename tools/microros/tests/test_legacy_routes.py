"""T05 carried route checks (T16): every legacy caller passes the admission hook before acting."""
from pathlib import Path
import re
import unittest

FIRMWARE = Path(__file__).resolve().parents[3] / "Firmware"


class LegacyRouteTests(unittest.TestCase):
    def test_hook_precedes_m28_and_dispatch(self):
        body = (FIRMWARE / "src/Consoles.cpp").read_text()
        start = body.index("bool dispatch_line(OutputStream& os, const char *ln)")
        hook = body.index("microros_hooks::legacy_admit(os, ln)", start)
        self.assertLess(hook, body.index('line.rfind("M28 ", 0)', start))   # M28 regression
        self.assertLess(hook, body.index("THEDISPATCHER->dispatch(", start))

    def test_callers_reach_dispatch_line(self):
        callers = {"src/modules/tools/switch/Switch.cpp": 2,          # input on/off commands
                   "src/CommandShell.cpp": 2,                          # subroutines, nested shell lines
                   "src/modules/tools/zprobe/CartGridStrategy.cpp": 3}  # before/after probe lines
        for path, count in callers.items():
            text = (FIRMWARE / path).read_text()
            self.assertGreaterEqual(len(re.findall(r"\bdispatch_line\(", text)), count, path)

    def test_module_uses_route_decision(self):
        module = (FIRMWARE / "src/modules/utils/microros/MicroRosModule.cpp").read_text()
        body = module[module.index("bool MicroRosModule::admit_legacy"):]
        body = body[:body.index("\n}\n")]
        self.assertIn("LegacyAdmission::admitted_without_lease(", body)
        self.assertIn("inbox_->admit_legacy(", body)


if __name__ == "__main__":
    unittest.main()
