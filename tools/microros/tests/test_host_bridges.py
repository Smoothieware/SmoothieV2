"""B9 to B11 host bridges: parameters, trajectories, standard types (pure Python, fake board)."""
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "ros2/smoothie_host"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from smoothie_host.bridges import (ParameterBridge, build_urdf, from_setting_value, temperature_sample,  # noqa: E402
                                   to_setting_value, trajectory_to_moves)
from smoothie_host.bridges import TrajectoryRunner  # noqa: E402
from smoothie_host.core import ActionBridge, OpState, Status  # noqa: E402
from test_host_client import FakeBoard, client  # noqa: E402


class SettingsBoard(FakeBoard):
    def _handle(self, service, request):
        if service == "config/get":
            if request["name"] != "motion.z_axis_max_speed":
                return {"result": {"status": Status.NOT_CONFIGURED}}
            return {"result": {"status": Status.OK}, "generation": 9, "source": "config", "writable": True,
                    "restart_required": False, "persistence_supported": True,
                    "value": {"kind": 3, "real_value": 300.0}}
        return super()._handle(service, request)


def lease_client(board):
    c = client(board)
    c.acquire()
    return c


class ParameterTests(unittest.TestCase):
    def test_value_round_trip_and_types(self):
        for value in (True, 7, 2.5, "text"):
            self.assertEqual(from_setting_value(to_setting_value(value)), value)
        self.assertEqual(to_setting_value(True)["kind"], 1)  # bool is not an integer
        with self.assertRaises(ValueError):
            to_setting_value(float("nan"))
        with self.assertRaises(TypeError):
            to_setting_value(None)

    def test_get_set_save(self):
        board = SettingsBoard()
        bridge = ParameterBridge(lease_client(board), ["motion.z_axis_max_speed"])
        status, value, info = bridge.get("motion.z_axis_max_speed")
        self.assertEqual((status, value, bridge.generation), (Status.OK, 300.0, 9))
        self.assertTrue(info["writable"] and not info["restart_required"])
        self.assertEqual(bridge.get("motion.unknown")[0], Status.NOT_CONFIGURED)
        out = bridge.set("motion.z_axis_max_speed", 250.0, stage=True)
        self.assertTrue(out.queued)
        service, payload = board.applied[-1]
        self.assertEqual((service, payload["mode"], payload["expected_generation"]), ("config/set", 2, 9))
        self.assertEqual(bridge.set("motion.unknown", 1).status, Status.NOT_CONFIGURED)
        self.assertTrue(bridge.save(["motion.z_axis_max_speed"]).queued)
        self.assertEqual(board.applied[-1][1]["setting_ids"], ["motion.z_axis_max_speed"])
        self.assertEqual(bridge.save(["nope"]).status, Status.INVALID)


JOINTS = {"x": {"resource_id": "axis_x", "kind": "linear"}, "a": {"resource_id": "axis_a", "kind": "rotary"}}


class TrajectoryTests(unittest.TestCase):
    def test_segments_speed_and_duration(self):
        moves = trajectory_to_moves(["x", "a"], [
            {"time_from_start": 0.0, "positions": [0.0, 0.0]},
            {"time_from_start": 0.5, "positions": [0.1, 0.5]},
            {"time_from_start": 1.5, "positions": [0.1, 0.0]}], JOINTS)
        self.assertEqual(len(moves), 2)
        self.assertAlmostEqual(moves[0]["linear_speed"], 0.2)
        self.assertAlmostEqual(moves[0]["angular_speed"], 1.0)
        self.assertEqual(moves[0]["max_duration_ms"], 500)
        self.assertEqual(moves[1]["linear_speed"], 0.0)
        self.assertEqual(moves[1]["targets"][0], {"resource_id": "axis_x", "position": 0.1})

    def test_refusals(self):
        ok = [{"time_from_start": 0.0, "positions": [0.0]}, {"time_from_start": 1.0, "positions": [1.0]}]
        for names, points in ((["x"], ok[:1]), (["z"], ok), (["x", "x"], ok), ([], ok),
                              (["x"], [ok[0], {"time_from_start": 0.0, "positions": [1.0]}]),
                              (["x"], [ok[0], {"time_from_start": 1.0, "positions": [float("inf")]}]),
                              (["x"], [ok[0], {"time_from_start": 1.0, "positions": [1.0, 2.0]}])):
            with self.assertRaises(ValueError):
                trajectory_to_moves(names, points, JOINTS)
        with self.assertRaises(ValueError):
            trajectory_to_moves(["x"], ok, JOINTS, max_segments=0)


class RunnerTests(unittest.TestCase):
    def setUp(self):
        self.board = FakeBoard()
        self.client = lease_client(self.board)
        self.bridge = ActionBridge(self.client)
        self.moves = trajectory_to_moves(["x"], [{"time_from_start": float(i), "positions": [0.1 * i]}
                                                 for i in range(4)], JOINTS)
        self.ids = iter(bytes([i]) * 16 for i in range(1, 50))
        self.runner = TrajectoryRunner(self.bridge, self.moves, lambda: next(self.ids))

    def moves_sent(self):
        return [p for s, p in self.board.applied if s == "motion/move"]

    def test_segments_run_in_order_one_at_a_time(self):
        self.assertEqual(self.runner.step(), "running")
        self.assertEqual(len(self.moves_sent()), 1)
        self.assertEqual(self.runner.step(), "running")   # first still running: nothing new sent
        self.assertEqual(len(self.moves_sent()), 1)
        for seq in (1, 2, 3):
            self.board.finish(seq, OpState.SUCCEEDED)
            state = self.runner.step()
            while state == "running" and len(self.moves_sent()) == seq and seq < 3:
                state = self.runner.step()
        self.assertEqual(len(self.moves_sent()), 3)
        self.assertEqual(self.runner.step(), "succeeded")
        self.assertEqual(self.runner.segments_done, 3)

    def test_failure_stops_later_segments(self):
        self.runner.step()
        self.board.finish(1, OpState.FAILED)
        self.assertEqual(self.runner.step(), "failed")
        self.assertEqual(len(self.moves_sent()), 1)
        self.assertEqual(self.runner.step(), "failed")   # terminal: no new send

    def test_cancel_before_next_segment(self):
        self.runner.step()
        self.runner.cancel()
        self.board.finish(1, OpState.SUCCEEDED)
        self.assertEqual(self.runner.step(), "cancelled")
        self.assertEqual(len(self.moves_sent()), 1)

    def test_reboot_is_indeterminate(self):
        self.runner.step()
        self.board.reboot()
        self.assertEqual(self.runner.step(), "indeterminate")
        self.assertEqual(len(self.moves_sent()), 1)


class ServerWiringTests(unittest.TestCase):
    """Runs node.trajectory_server against stand-in rclpy/control_msgs modules and a fake board."""

    def run_server(self, names, positions_by_point, finish):
        import types
        from unittest import mock
        captured, board = {}, FakeBoard()

        class Result:
            SUCCESSFUL, INVALID_GOAL, PATH_TOLERANCE_VIOLATED = 0, -1, -4
            error_code, error_string = 99, ""

        fjt = types.SimpleNamespace(Result=Result)

        class Node:
            def declare_parameter(self, name, default):
                values = {"board_namespace": "b", "control_enabled": True, "poll_period_s": 0.0,
                          "joint_names": ["x"], "joint_resource_ids": ["axis_x"], "joint_kinds": ["linear"]}
                return types.SimpleNamespace(value=values[name])

            def get_logger(self):
                return types.SimpleNamespace(error=lambda *_: None)

            def destroy_node(self):
                pass

        class Executor:
            def add_node(self, _):
                pass

            def spin(self):
                captured["result"] = captured["execute"](handle)

        class Handle:
            is_cancel_requested = False
            outcome = None
            request = types.SimpleNamespace(trajectory=types.SimpleNamespace(
                joint_names=names, points=[types.SimpleNamespace(
                    time_from_start=types.SimpleNamespace(sec=i, nanosec=0), positions=p)
                    for i, p in enumerate(positions_by_point)]))

            def succeed(self): self.outcome = "succeeded"
            def abort(self): self.outcome = "aborted"
            def canceled(self): self.outcome = "canceled"

        handle = Handle()

        class Server:
            def __init__(self, node, type_, name, execute, cancel_callback=None, callback_group=None):
                captured["execute"], captured["name"] = execute, name
                captured["group"] = callback_group

            def destroy(self):
                pass

        class Transport:
            def __init__(self, node):
                pass

            def call(self, namespace, service, request):
                reply = board.call(namespace, service, request)
                for seq in list(board.ops):
                    if board.ops[seq]["state"] == int(OpState.RUNNING) and finish:
                        board.finish(seq, finish)
                return reply

        modules = {
            "rclpy": types.SimpleNamespace(init=lambda **_: None, create_node=lambda _: Node(), shutdown=lambda: None),
            "rclpy.action": types.SimpleNamespace(ActionServer=Server, CancelResponse=types.SimpleNamespace(ACCEPT=1)),
            "rclpy.executors": types.SimpleNamespace(MultiThreadedExecutor=Executor),
            "rclpy.callback_groups": types.SimpleNamespace(ReentrantCallbackGroup=lambda: "reentrant"),
            "control_msgs": types.SimpleNamespace(),
            "control_msgs.action": types.SimpleNamespace(FollowJointTrajectory=fjt)}
        from smoothie_host import node as host_node
        with mock.patch.dict(sys.modules, modules), mock.patch.object(host_node, "RclpyTransport", Transport):
            self.assertEqual(host_node.trajectory_server([]), 0)
        return captured, handle, board

    def test_success_runs_segments(self):
        captured, handle, board = self.run_server(["x"], [[0.0], [0.1], [0.2]], OpState.SUCCEEDED)
        self.assertEqual(captured["name"], "b/follow_joint_trajectory")
        self.assertEqual(captured["group"], "reentrant")  # cancel runs during a goal
        self.assertEqual((handle.outcome, captured["result"].error_code), ("succeeded", 0))
        self.assertEqual(len([1 for s, _ in board.applied if s == "motion/move"]), 2)

    def test_failed_segment_aborts(self):
        captured, handle, board = self.run_server(["x"], [[0.0], [0.1], [0.2]], OpState.FAILED)
        self.assertEqual((handle.outcome, captured["result"].error_code), ("aborted", -4))
        self.assertEqual(len([1 for s, _ in board.applied if s == "motion/move"]), 1)

    def test_unmapped_joint_is_invalid_goal_and_sends_nothing(self):
        captured, handle, board = self.run_server(["nope"], [[0.0], [0.1]], OpState.SUCCEEDED)
        self.assertEqual((handle.outcome, captured["result"].error_code), ("aborted", -1))
        self.assertEqual([s for s, _ in board.applied if s == "motion/move"], [])


class StandardTypeTests(unittest.TestCase):
    def test_temperature_sample(self):
        row = {"id": "hotend", "sample_valid": True, "sensor_fault": 0, "sample": {"temperature": 201.5}}
        self.assertEqual(temperature_sample(row), {"frame_id": "hotend", "temperature": 201.5, "variance": 0.0})
        self.assertIsNone(temperature_sample(dict(row, sample_valid=False)))
        self.assertIsNone(temperature_sample(dict(row, sensor_fault=1)))

    def test_urdf(self):
        xml = build_urdf("prime", [
            {"name": "x", "kind": "linear", "axis": "x", "lower": 0.0, "upper": 0.3, "max_velocity": 0.5, "max_effort": 10.0},
            {"name": "a", "kind": "rotary", "axis": "z"}])
        root = ET.fromstring(xml)
        joints = {j.get("name"): j for j in root.findall("joint")}
        self.assertEqual(joints["x"].get("type"), "prismatic")
        self.assertEqual(joints["a"].get("type"), "continuous")
        self.assertEqual(joints["x"].find("limit").get("velocity"), "0.5")
        for bad in ({"name": "x", "kind": "linear"},
                    {"name": "x", "kind": "linear", "lower": 0.0, "upper": 1.0},
                    {"name": "x", "kind": "rotary", "axis": "w"}, {"name": "x", "kind": "odd"}):
            with self.assertRaises(ValueError):
                build_urdf("r", [bad])


if __name__ == "__main__":
    unittest.main()
