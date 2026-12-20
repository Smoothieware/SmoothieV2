"""ROS API calls stay in ROS-task-owned files (T02 atomic and thread audits).

The library profile sets RCUTILS_NO_64_ATOMIC and RCUTILS_NO_THREAD_SUPPORT.
The first makes rcutils define global __atomic_*_8 helpers as hashed spin
locks; the second makes the rcutils error state a plain global. Both are safe
only while exactly one task calls rcl/rclc/rcutils/rmw and no interrupt or
other task uses 64-bit atomics. This test enforces that ownership in source.
"""

from pathlib import Path
import re
import unittest

FIRMWARE = Path(__file__).resolve().parents[3] / "Firmware"
ROS_TASK_FILES = {
    "src/modules/utils/microros/RosBoardStack.cpp",  # also refuses non-owner tasks at runtime
    "src/modules/utils/microros/RosContext.cpp",
    "src/modules/utils/microros/RosCustomTransport.cpp",
    "src/modules/utils/microros/RosCommandService.cpp",  # handlers run only from RosBoardStack::serve
    "src/modules/utils/microros/RosMotionService.cpp",  # handlers run only from RosBoardStack::serve
    "src/modules/utils/microros/RosTopicPublisher.cpp",  # runs only from RosBoardStack::publish_topics
    "src/modules/utils/microros/RosEntities.cpp",
    "src/modules/utils/microros/RosWaitSet.cpp",
}
ROS_CALL = re.compile(r"\b(?:rcl|rclc|rcutils|rmw|rmw_uros|uxr)_[a-z0-9_]+\s*\(")
ATOMIC_64 = re.compile(r"atomic<\s*(?:u?int64_t|(?:unsigned\s+)?long\s+long|double)\s*>|"
                       r"\batomic_u?llong\b|\batomic_u?int64_t\b|__atomic_\w+_8\b|"
                       r"_Atomic\s+(?:u?int64_t|(?:unsigned\s+)?long\s+long|double)")
COMMENT = re.compile(r"//[^\n]*|/\*.*?\*/", re.S)


def scan(root: Path):
    ros_calls, atomics = [], []
    for path in sorted(root.rglob("*")):
        if path.suffix not in {".c", ".cpp", ".h", ".hpp"} or not path.is_file():
            continue
        text = COMMENT.sub("", path.read_text(encoding="utf-8", errors="replace"))
        relative = path.relative_to(root).as_posix()
        if ROS_CALL.search(text) and relative not in ROS_TASK_FILES:
            ros_calls.append(relative)
        if ATOMIC_64.search(text):
            atomics.append(relative)
    return ros_calls, atomics


class RosApiConfinementTests(unittest.TestCase):
    def test_detector_flags_foreign_call_and_wide_atomic(self):
        import tempfile, os
        with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
            root = Path(directory)
            (root / "src").mkdir()
            (root / "src/Isr.cpp").write_text("void f(){ rcl_publish(0,0,0); }\n")
            (root / "src/Wide.h").write_text("#include <atomic>\nstd::atomic<uint64_t> t;\n")
            (root / "src/Ok.cpp").write_text("// rcl_publish( in a comment\nstd::atomic_uint32_t x;\n")
            calls, atomics = scan(root)
            self.assertEqual(calls, ["src/Isr.cpp"])
            self.assertEqual(atomics, ["src/Wide.h"])

    def test_ros_calls_only_in_ros_task_files(self):
        calls, _ = scan(FIRMWARE)
        self.assertEqual(calls, [], "ROS API used outside the ROS task: update the audit first")

    def test_firmware_has_no_64_bit_atomics(self):
        _, atomics = scan(FIRMWARE)
        self.assertEqual(atomics, [], "64-bit atomics would use the rcutils spin-lock helpers")

    def test_allowlisted_files_exist(self):
        for relative in ROS_TASK_FILES:
            self.assertTrue((FIRMWARE / relative).is_file(), relative)


if __name__ == "__main__":
    unittest.main()
