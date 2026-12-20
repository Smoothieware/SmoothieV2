"""T06 audit of every halt handler reached by the safety supervisor sink.

The supervisor task calls Module::broadcast_halt(true). Each on_halt body is
pinned here with its audited classification; a new or changed handler fails
until it is re-audited. Parts that may wait on a lock, allocate or print are
skipped in the supervisor task (microros_hooks::in_safety_task) and completed
by the deferred reconciliation in the command thread. The position resync at
the end of the broadcast is not deferred: a hook there changes the -O0 image.
"""
import hashlib
from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[3]
SRC = ROOT / "Firmware/src"
DEFINITION = re.compile(r"^void (\w+)::on_halt\(bool \w*\)\s*\{", re.M)
HOOK = "(microros_hooks::enabled && microros_hooks::in_safety_task())"

# class -> (sha256 prefix of the body, what it does in the supervisor task)
AUDITED = {
    "Conveyor": ("69b1765a8beb", "flags only (flush, clear hold); bounded"),
    "Robot": ("93a6a4e04917", "enable pins and stop_moving; driver enable over SPI deferred"),
    "TemperatureControl": ("b1e7a6d93100", "heater pin off, target cleared; bounded"),
    "Switch": ("8a697420e0f6", "output pin to halt value (PWM honors halt_set_to in micro-ROS builds); bounded"),
    "Laser": ("6b69c21ca855", "PWM power 0; bounded"),
    "Lathe": ("c312a7190a8c", "flag only; bounded"),
    "Player": ("1f6d86010481", "suspend cleanup (heap, console output) deferred"),
    "FilamentDetector": ("cc6154b8042b", "flags only; bounded"),
}


def bodies():
    found = {}
    for path in SRC.rglob("*.cpp"):
        if "microros" in path.parts:
            continue
        text = path.read_text(errors="replace")
        for match in DEFINITION.finditer(text):
            depth, i = 1, match.end()
            while depth:
                depth += {"{": 1, "}": -1}.get(text[i], 0)
                i += 1
            found[match.group(1)] = text[match.start():i]
    return found


class HaltAuditTests(unittest.TestCase):
    def test_every_handler_is_audited(self):
        found = bodies()
        self.assertEqual(sorted(found), sorted(AUDITED))
        for name, body in found.items():
            digest = hashlib.sha256(body.encode()).hexdigest()[:12]
            self.assertEqual(digest, AUDITED[name][0], f"{name}::on_halt changed: re-audit ({digest})")

    def test_unbounded_parts_are_deferred(self):
        robot = (SRC / "robot/Robot.cpp").read_text()
        self.assertIn(f"if(!{HOOK}) a->enable(false);", robot)
        # The position resync at the end of the broadcast stays in the supervisor
        # task, as mainstream already runs it from a comms thread (^X); the
        # command thread runs it again in the deferred reconciliation.
        self.assertIn("    ActuatorCoordinates actuator_pos;\n", robot)
        self.assertIn(f"if(flg && suspended && !{HOOK})", (SRC / "modules/utils/player/Player.cpp").read_text())
        for name, body in bodies().items():
            if name in ("Robot", "Player"):
                continue
            for banned in ("printf", "puts", "new ", "malloc", "std::string", "xSemaphoreTake", "lock(", "->enable("):
                self.assertNotIn(banned, body, f"{name}::on_halt uses {banned} in the supervisor task")

    def test_sink_is_the_halt_broadcast_only(self):
        module = (SRC / "modules/utils/microros/MicroRosModule.cpp").read_text()
        self.assertIn("void immediate_sink(void *, SafetySupervisor::Reason) { Module::broadcast_halt(true); }", module)
        tail = (SRC / "Module.cpp").read_text()
        self.assertIn("Robot::getInstance()->reset_position_from_current_actuator_position();", tail)


if __name__ == "__main__":
    unittest.main()
