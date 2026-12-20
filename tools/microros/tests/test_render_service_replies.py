"""Until the command contracts exist (T05), every MCU service answers NOT_READY.

The reply table must follow the entity table's service order, take each
request (an untaken request keeps the wait set ready and spins the ROS task)
and mark the response's own status path: receipt (ingress REJECTED) or result.
"""
import os
from pathlib import Path
import re
import sys
import tempfile
import unittest

TOOLS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLS))

from endpoint_manifest import SERVICE_TYPES  # noqa: E402
import render_service_replies  # noqa: E402

PACKAGE = TOOLS.parents[1] / "ros2/smoothie_interfaces"


def response_field(service):
    text = (PACKAGE / "srv" / f"{service}.srv").read_text().split("---")[1]
    for line in text.splitlines():
        line = line.split("#", 1)[0].strip()
        if line and "=" not in line:
            return line.split()[1]
    raise AssertionError(service)


class RenderServiceRepliesTests(unittest.TestCase):
    def render(self):
        directory = tempfile.TemporaryDirectory(dir=os.environ.get("MICROROS_TEST_TMP"))
        self.addCleanup(directory.cleanup)
        output = Path(directory.name) / "RosServiceReplies.inc"
        counts = render_service_replies.render(PACKAGE, output)
        return output.read_text(), counts

    def test_one_reply_per_service_in_entity_order(self):
        text, counts = self.render()
        self.assertEqual(counts["services"], len(SERVICE_TYPES))
        table = text.split("reply_not_ready_table[] = {")[1].split("};")[0]
        self.assertEqual(re.findall(r"reply_(\w+)", table), list(SERVICE_TYPES.values()))

    def test_each_reply_takes_then_marks_its_status_path(self):
        text, _ = self.render()
        for service in SERVICE_TYPES.values():
            body = text.split(f"inline bool reply_{service}(")[1].split("\n}\n")[0]
            self.assertLess(body.index("rcl_take_request"), body.index("rcl_send_response"), service)
            if response_field(service) == "receipt":
                self.assertIn("value.receipt.ingress = smoothie_interfaces__msg__Receipt__REJECTED;", body)
                self.assertIn("value.receipt.status = smoothie_interfaces__msg__Status__NOT_READY;", body)
            else:
                self.assertEqual(response_field(service), "result", service)
                self.assertIn("value.result.status = smoothie_interfaces__msg__Status__NOT_READY;", body)

    def test_shared_buffer_covers_every_request_and_response(self):
        text, _ = self.render()
        for service in SERVICE_TYPES.values():
            for part in ("Request", "Response"):
                self.assertIn(f"sizeof(Storage_smoothie_interfaces__srv__{service}_{part})", text)

    def test_service_indexes_follow_entity_order(self):
        text, _ = self.render()
        for index, service in enumerate(SERVICE_TYPES.values()):
            self.assertIn(f"    ros_service_{service} = {index},", text)
        self.assertIn("request_buffer_bytes = reply_max_of(request_sizes);", text)

    def test_refuses_to_overwrite(self):
        with tempfile.TemporaryDirectory(dir=os.environ.get("MICROROS_TEST_TMP")) as directory:
            output = Path(directory) / "RosServiceReplies.inc"
            output.write_text("")
            with self.assertRaises(ValueError):
                render_service_replies.render(PACKAGE, output)


if __name__ == "__main__":
    unittest.main()
