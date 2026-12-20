"""T07 motion binding source checks: modal isolation and shared-file hooks."""
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[3]
SRC = ROOT / "Firmware/src"
BINDING = SRC / "modules/utils/microros/MotionBinding.cpp"


class MotionBindingTests(unittest.TestCase):
    def test_moves_bypass_gcode_modal_state(self):
        text = BINDING.read_text()
        # Moves go through the typed absolute-machine boundary only.
        self.assertIn("delta_move(delta, rate", text)
        for banned in ("process_move", "append_line", "inch_mode", "absolute_mode", "current_wcs",
                       "feed_rate", "seek_rate", "push_state", "pop_state", "G0", "G1"):
            self.assertFalse(banned in text, banned)
        # The only G-code dispatched is the configured homing procedure.
        self.assertEqual(re.findall(r'"(G\d+)', text), ["G28"])

    def test_shared_headers_gain_friend_only(self):
        for header, anchor in (("robot/Robot.h", "private: friend class MotionBinding;"),
                               ("robot/StepTicker.h", "static bool started; friend class MotionBinding;"),
                               ("modules/tools/endstops/Endstops.h",
                                "std::vector<homing_info_t> homing_axis; friend class MotionBinding;"),
                               ("robot/StepperMotor.h", "private: friend class MotorBinding;"),
                               ("robot/drivers/TMC26X.h", "uint32_t max_current; friend class MotorBinding;"),
                               ("robot/drivers/TMC2590.h", "uint32_t max_current; friend class MotorBinding;")):
            self.assertIn(anchor, (SRC / header).read_text(), header)

    def test_motor_slaves_reached_through_master(self):
        # Robot never registers a slave in actuators[]: the binding must take
        # it from its master, or a slave would silently miss current changes.
        text = (SRC / "modules/utils/microros/MotorBinding.cpp").read_text()
        self.assertIn("m->get_slave()", text)
        self.assertIn("motors_[s->get_motor_id()] = s;", text)

    def test_discard_only_after_hold(self):
        core = (SRC / "modules/utils/microros/MotionCore.cpp").read_text()
        # The held block is dropped only once the ticker holds or the queue is idle.
        self.assertIn("if (!(m_.holding() || m_.idle())) return;\n        m_.discard();", core)


if __name__ == "__main__":
    unittest.main()
