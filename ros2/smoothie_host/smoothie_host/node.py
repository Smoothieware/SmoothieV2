"""rclpy layer: ROS services <-> core.py dictionaries, and the host actions.

Read-only by default: `smoothie_host` (CLI) only calls read services, and
`smoothie_actions` serves the eight actions only when started with
`control_enabled:=true`. No goal is ever replayed after a board restart; an
unknown outcome ends the goal ABORTED with status BOOT_CHANGED or
HISTORY_EXPIRED.

The Move action and the trajectory server have run against a Prime board
(2026-11-26); see documentation/micro-ros/testing.md for what has not.
"""
from __future__ import annotations

import argparse
import time
import uuid as uuidlib

from . import core


def _element_type(msg, name: str):
    """Message class of a sequence field, from its declared type, e.g.
    'sequence<smoothie_interfaces/AxisTarget, 6>' (an empty list has no
    element to copy the class from; found on the first board run)."""
    import importlib
    declared = msg.get_fields_and_field_types()[name]
    if "<" not in declared:
        raise ValueError(f"cannot infer element type of {name}")
    inner = declared[declared.index("<") + 1:declared.rindex(">")].split(",")[0].strip()
    parts = inner.split("/")
    return getattr(importlib.import_module(f"{parts[0]}.msg"), parts[-1])


def _to_msg(msg, data: dict):
    for name, value in data.items():
        if not hasattr(msg, name):
            raise ValueError(f"{type(msg).__name__} has no field {name}")
        current = getattr(msg, name)
        if isinstance(value, dict):
            _to_msg(current, value)
        elif isinstance(value, (bytes, bytearray)):
            setattr(msg, name, list(value))
        elif isinstance(value, list) and value and isinstance(value[0], dict):
            item_type = type(current[0]) if len(current) else _element_type(msg, name)
            items = [_to_msg(item_type(), v) for v in value]
            setattr(msg, name, items)
        else:
            setattr(msg, name, value)
    return msg


def _to_dict(msg):
    if hasattr(msg, "get_fields_and_field_types"):
        return {name: _to_dict(getattr(msg, name)) for name in msg.get_fields_and_field_types()}
    if isinstance(msg, (list, tuple)) or type(msg).__name__ == "ndarray":
        values = list(msg)
        if values and all(isinstance(v, int) and 0 <= v < 256 for v in values):
            return bytes(values)
        return [_to_dict(v) for v in values]
    return msg


class RclpyTransport:
    """core.Transport over rclpy service clients, one per (namespace, service)."""

    def __init__(self, node, timeout_s: float = 1.0):
        import importlib
        import threading

        from rclpy.executors import SingleThreadedExecutor

        self.node = node
        # A private executor and a lock: calls may come from action callbacks
        # while another executor is spinning (found on the first board run).
        self.executor = SingleThreadedExecutor(context=node.context)
        self.lock = threading.RLock()
        self.timeout_s = timeout_s
        self.clients = {}
        self.srv = importlib.import_module("smoothie_interfaces.srv")

    def call(self, namespace: str, service: str, request: dict) -> dict:
        with self.lock:
            return self._call(namespace, service, request)

    def _call(self, namespace: str, service: str, request: dict) -> dict:
        from .manifest import SERVICE_TYPES
        key = (namespace, service)
        if key not in self.clients:
            srv_type = getattr(self.srv, SERVICE_TYPES[service])
            self.clients[key] = (srv_type, self.node.create_client(srv_type, f"{namespace}/{service}"))
        srv_type, client = self.clients[key]
        if not client.wait_for_service(timeout_sec=self.timeout_s):
            raise core.ResponseLost(f"{namespace}/{service} not available")
        future = client.call_async(_to_msg(srv_type.Request(), request))
        self.executor.add_node(self.node)
        try:
            self.executor.spin_until_future_complete(future, timeout_sec=self.timeout_s)
        finally:
            self.executor.remove_node(self.node)
        if not future.done() or future.result() is None:
            raise core.ResponseLost(f"{namespace}/{service}: no response")
        return _to_dict(future.result())


def cli(argv=None) -> int:
    """Read-only inspection: info, capabilities, operations/get, requests/get."""
    import rclpy

    parser = argparse.ArgumentParser(description="Read-only Smoothieboard micro-ROS client")
    parser.add_argument("--namespace", default="", help="prefix of the board endpoints (empty: the firmware creates them at the root)")
    parser.add_argument("service", choices=sorted(core_read_services()))
    args = parser.parse_args(argv)
    rclpy.init()
    node = rclpy.create_node("smoothie_host_cli")
    try:
        client = core.BoardClient(RclpyTransport(node), args.namespace)
        print(client.read(args.service))
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def core_read_services():
    from .manifest import READ_SERVICES
    return READ_SERVICES


def actions(argv=None) -> int:
    """Serves the host actions for one board, mapping each to its service."""
    import rclpy
    from rclpy.action import ActionServer, CancelResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    import smoothie_interfaces.action as action_types

    from .manifest import HOST_ACTIONS

    rclpy.init(args=argv)
    node = rclpy.create_node("smoothie_actions")
    namespace = node.declare_parameter("board_namespace", "").value
    enabled = node.declare_parameter("control_enabled", False).value
    poll_s = node.declare_parameter("poll_period_s", 0.1).value
    if not enabled:
        node.get_logger().error("control_enabled is false: actions would move the machine; refusing to serve")
        rclpy.shutdown()
        return 1
    calls = rclpy.create_node("smoothie_actions_calls")  # never in the server executor
    client = core.BoardClient(RclpyTransport(calls), namespace, control_enabled=True,
                              clock=lambda: int(time.monotonic() * 1000))
    client.refresh_identity()
    bridge = core.ActionBridge(client)
    keeper = None
    group = ReentrantCallbackGroup()  # cancel requests must run while a goal executes

    def execute(name, type_):
        def run(handle):
            nonlocal keeper
            if not client.lease_valid():
                client.acquire()
                keeper = core.LeaseKeeper(client)
            goal_id = bytes(handle.goal_id.uuid)
            result = type_.Result()
            try:
                g = bridge.start(goal_id, name, _to_dict(handle.request))
            except (ValueError, core.LeaseLost) as error:
                result.result.status = int(core.Status.INVALID)
                result.result.detail = str(error)[:96]
                handle.abort()
                return result
            while not g.done:
                if handle.is_cancel_requested:
                    bridge.cancel(goal_id)
                if keeper is not None and not keeper.tick():
                    break  # lease lost: the board halts; report what is known
                time.sleep(poll_s)
                g = bridge.poll(goal_id)
                if g.last:
                    feedback = type_.Feedback()
                    _to_msg(feedback.status, g.last)
                    handle.publish_feedback(feedback)
            result.result.status = int(g.status)
            if g.last:
                _to_msg(result.status, g.last)
            if g.state == core.OpState.SUCCEEDED and not g.indeterminate:
                handle.succeed()
            elif g.state == core.OpState.CANCELLED:
                handle.canceled()
            else:
                handle.abort()
            return result
        return run

    servers = [ActionServer(node, getattr(action_types, type_name), f"{namespace}/{name}",
                            execute(name, getattr(action_types, type_name)),
                            cancel_callback=lambda _req: CancelResponse.ACCEPT,
                            callback_group=group)
               for name, type_name in HOST_ACTIONS.items()]
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        for server in servers:
            server.destroy()
        if client.lease.held:
            client.release()
        node.destroy_node()
        rclpy.shutdown()
    return 0


def new_goal_id() -> bytes:
    return uuidlib.uuid4().bytes


def trajectory_server(argv=None) -> int:
    """`control_msgs/FollowJointTrajectory` server for one board (host side, no firmware cost).

    Parameters: board_namespace, control_enabled (must be true), poll_period_s,
    joint_names (list), joint_resource_ids (list, same order), joint_kinds
    (list of "linear" or "rotary"). A trajectory becomes one motion/move per
    segment, run in order; the first failure, cancel or unknowable outcome stops it.
    The board is not a sampled position controller: this is segment-wise point-to-point motion.
    """
    import rclpy
    from rclpy.action import ActionServer, CancelResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from control_msgs.action import FollowJointTrajectory as FJT

    from .bridges import TrajectoryRunner, trajectory_to_moves

    rclpy.init(args=argv)
    node = rclpy.create_node("smoothie_trajectory")
    namespace = node.declare_parameter("board_namespace", "").value
    enabled = node.declare_parameter("control_enabled", False).value
    poll_s = node.declare_parameter("poll_period_s", 0.05).value
    names = list(node.declare_parameter("joint_names", [""]).value)
    ids = list(node.declare_parameter("joint_resource_ids", [""]).value)
    kinds = list(node.declare_parameter("joint_kinds", [""]).value)
    if not enabled or not names or names == [""] or not (len(names) == len(ids) == len(kinds)):
        node.get_logger().error("needs control_enabled and equal-length joint_names, joint_resource_ids, joint_kinds")
        rclpy.shutdown()
        return 1
    joints = {n: {"resource_id": i, "kind": k} for n, i, k in zip(names, ids, kinds)}
    calls = rclpy.create_node("smoothie_trajectory_calls")
    client = core.BoardClient(RclpyTransport(calls), namespace, control_enabled=True,
                              clock=lambda: int(time.monotonic() * 1000))
    client.refresh_identity()
    bridge = core.ActionBridge(client)
    state = {"keeper": None}

    def execute(handle):
        result = FJT.Result()
        trajectory = handle.request.trajectory
        try:
            if not client.lease_valid():
                client.acquire()
                state["keeper"] = core.LeaseKeeper(client)
            points = [{"time_from_start": p.time_from_start.sec + p.time_from_start.nanosec * 1e-9,
                       "positions": list(p.positions)} for p in trajectory.points]
            runner = TrajectoryRunner(bridge, trajectory_to_moves(list(trajectory.joint_names), points, joints),
                                      new_goal_id)
        except (ValueError, core.LeaseLost):
            result.error_code = FJT.Result.INVALID_GOAL
            handle.abort()
            return result
        while runner.step() == runner.RUNNING:
            if handle.is_cancel_requested:
                runner.cancel()
            if state["keeper"] is not None and not state["keeper"].tick():
                break
            time.sleep(poll_s)
        if runner.state == runner.SUCCEEDED:
            result.error_code = FJT.Result.SUCCESSFUL
            handle.succeed()
        elif runner.state == runner.CANCELLED:
            handle.canceled()
        else:
            result.error_code = FJT.Result.PATH_TOLERANCE_VIOLATED
            result.error_string = f"stopped after {runner.segments_done} segments: {runner.state}"
            handle.abort()
        return result

    server = ActionServer(node, FJT, f"{namespace}/follow_joint_trajectory", execute,
                          cancel_callback=lambda _req: CancelResponse.ACCEPT,
                          callback_group=ReentrantCallbackGroup())
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        server.destroy()
        if client.lease.held:
            client.release()
        node.destroy_node()
        rclpy.shutdown()
    return 0
