"""Host bridges that need no firmware: parameters, trajectories, standard types.

Free of rclpy, like core.py; the ROS layer only moves dictionaries.

* ParameterBridge (B9): ROS parameters backed by `config/get`, `config/set`
  and `config/save`. The firmware allowlist stays the authority: a refused
  name or value comes back as the board's status, never silently accepted.
* trajectory_to_moves (B10): turns a joint trajectory into `motion/move`
  goals (FollowJointTrajectory, MoveIt, ros2_control). One move per segment;
  nothing is sent here.
* temperature_sample / build_urdf (B11): standard `sensor_msgs/Temperature`
  content from a `temperatures/state` row, and a REP-103 URDF from the joint
  description the host knows.
"""
from __future__ import annotations

import math
from typing import Iterable
from xml.sax.saxutils import quoteattr

from .core import BoardClient, Outcome, Status

BOOL, INTEGER, REAL, TEXT = 1, 2, 3, 4          # SettingValue.kind
VIEW_EFFECTIVE, VIEW_PERSISTED = 1, 2           # GetSetting.view
MODE_TRANSIENT, MODE_STAGE = 1, 2               # SetSetting.mode
SAVE_EFFECTIVE, SAVE_STAGED = 1, 2              # SaveSettings.mode


def to_setting_value(value) -> dict:
    """Python value to a SettingValue dictionary (bool before int: bool is an int)."""
    if isinstance(value, bool):
        return {"kind": BOOL, "bool_value": value}
    if isinstance(value, int):
        return {"kind": INTEGER, "integer_value": value}
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ValueError("setting value must be finite")
        return {"kind": REAL, "real_value": value}
    if isinstance(value, str):
        return {"kind": TEXT, "text_value": value}
    raise TypeError(f"unsupported setting type {type(value).__name__}")


def from_setting_value(value: dict):
    kind = value["kind"]
    if kind == BOOL:
        return bool(value["bool_value"])
    if kind == INTEGER:
        return int(value["integer_value"])
    if kind == REAL:
        return float(value["real_value"])
    if kind == TEXT:
        return str(value["text_value"])
    raise ValueError(f"unknown setting kind {kind}")


class ParameterBridge:
    """ROS parameter semantics over the board's settings allowlist."""

    def __init__(self, client: BoardClient, names: Iterable[str]):
        self.client = client
        self.names = tuple(names)
        self.generation = 0

    def get(self, name: str, persisted: bool = False):
        """Returns (status, value or None, info). `info` carries writable and restart_required."""
        if name not in self.names:
            return Status.NOT_CONFIGURED, None, {}
        reply = self.client.read("config/get", {"name": name, "expected_generation": 0,
                                                "view": VIEW_PERSISTED if persisted else VIEW_EFFECTIVE})
        status = Status(reply["result"]["status"])
        if status != Status.OK:
            return status, None, {}
        self.generation = reply["generation"]
        info = {"writable": reply["writable"], "restart_required": reply["restart_required"],
                "persistence_supported": reply["persistence_supported"], "source": reply["source"]}
        return status, from_setting_value(reply["value"]), info

    def set(self, name: str, value, stage: bool = False) -> Outcome:
        """Transient change, or staged for a later save (also the way to change a restart-only key)."""
        if name not in self.names:
            return Outcome(None, Status.NOT_CONFIGURED)
        return self.client.submit("config/set", {
            "name": name, "value": to_setting_value(value),
            "expected_generation": self.generation, "mode": MODE_STAGE if stage else MODE_TRANSIENT})

    def save(self, names: Iterable[str] = ()) -> Outcome:
        """Writes the staged values (all, or the named ones) to the configuration file."""
        chosen = list(names)
        if len(chosen) > 8 or any(n not in self.names for n in chosen):
            return Outcome(None, Status.INVALID)
        return self.client.submit("config/save", {
            "expected_generation": self.generation, "mode": SAVE_STAGED, "setting_ids": chosen})


def trajectory_to_moves(joint_names: list[str], points: list[dict], joints: dict[str, dict],
                        max_segments: int = 512) -> list[dict]:
    """Segments of a joint trajectory as `motion/move` requests (without header).

    `points`: dicts with `time_from_start` (seconds) and `positions` (metres or
    radians, the trajectory's own units). `joints` maps a joint name to
    {"resource_id": axis id, "kind": "linear" or "rotary"}. Speed is the
    fastest joint over the segment; `max_duration_ms` is the segment time so
    the board refuses a move it cannot finish in time. Raises ValueError for
    anything it cannot send exactly; a partial trajectory is never produced.
    """
    if not joint_names or len(joint_names) > 6 or len(set(joint_names)) != len(joint_names):
        raise ValueError("1 to 6 distinct joints required")
    for name in joint_names:
        if name not in joints or joints[name].get("kind") not in ("linear", "rotary"):
            raise ValueError(f"joint {name} is not mapped to an axis")
    if not points or len(points) > max_segments + 1:
        raise ValueError("trajectory has no points or too many")
    last_time, previous, moves = None, None, []
    for point in points:
        t, positions = float(point["time_from_start"]), [float(p) for p in point["positions"]]
        if len(positions) != len(joint_names) or not math.isfinite(t) or not all(map(math.isfinite, positions)):
            raise ValueError("point does not match the joints or is not finite")
        if last_time is not None and t <= last_time:
            raise ValueError("point times must increase")
        if previous is not None:
            dt = t - last_time
            linear = angular = 0.0
            for name, a, b in zip(joint_names, previous, positions):
                speed = abs(b - a) / dt
                if joints[name]["kind"] == "linear":
                    linear = max(linear, speed)
                else:
                    angular = max(angular, speed)
            moves.append({"coordinate_frame": "machine",
                          "targets": [{"resource_id": joints[n]["resource_id"], "position": p}
                                      for n, p in zip(joint_names, positions)],
                          "linear_speed": linear, "angular_speed": angular,
                          "max_duration_ms": max(1, math.ceil(dt * 1000.0))})
        previous, last_time = positions, t
    if not moves:
        raise ValueError("a trajectory needs at least two points")
    return moves


def temperature_sample(row: dict) -> dict | None:
    """`sensor_msgs/Temperature` content for one `temperatures/state` row, or None without a valid reading."""
    if not row.get("sample_valid") or row.get("sensor_fault"):
        return None
    sample = row["sample"]
    return {"frame_id": row["id"], "temperature": float(sample["temperature"]), "variance": 0.0}


def build_urdf(robot: str, joints: list[dict]) -> str:
    """REP-103 URDF: one prismatic or continuous joint per axis, SI units.

    Each joint: name, kind ("linear" or "rotary"), axis (x, y, z), and for a
    linear joint lower and upper limits in metres; a rotary joint is continuous
    unless it has limits in radians.
    Limited joints also need max_velocity and max_effort (the board does not
    report them, so they are never invented).
    """
    links, body = ['  <link name="base_link"/>'], []
    vectors = {"x": "1 0 0", "y": "0 1 0", "z": "0 0 1"}
    for joint in joints:
        name, axis = joint["name"], joint.get("axis", "x")
        if axis not in vectors:
            raise ValueError(f"joint {name}: axis must be x, y or z")
        limits = joint.get("lower") is not None and joint.get("upper") is not None
        if joint["kind"] == "linear":
            if not limits:
                raise ValueError(f"joint {name}: a linear joint needs limits")
            kind = "prismatic"
        elif joint["kind"] == "rotary":
            kind = "revolute" if limits else "continuous"
        else:
            raise ValueError(f"joint {name}: unknown kind")
        links.append(f"  <link name={quoteattr(name + '_link')}/>")
        lines = [f"  <joint name={quoteattr(name)} type={quoteattr(kind)}>",
                 '    <parent link="base_link"/>', f"    <child link={quoteattr(name + '_link')}/>",
                 f'    <axis xyz="{vectors[axis]}"/>']
        if limits:
            if joint.get("max_velocity") is None or joint.get("max_effort") is None:
                raise ValueError(f"joint {name}: limits need max_velocity and max_effort (URDF requires them)")
            lines.append(f'    <limit lower="{joint["lower"]!r}" upper="{joint["upper"]!r}" '
                         f'effort="{joint["max_effort"]!r}" velocity="{joint["max_velocity"]!r}"/>')
        lines.append("  </joint>")
        body.append("\n".join(lines))
    return f"<?xml version=\"1.0\"?>\n<robot name={quoteattr(robot)}>\n" + "\n".join(links) + "\n" + "\n".join(body) + "\n</robot>\n"


class TrajectoryRunner:
    """Runs the segments of one trajectory in order through the action bridge.

    A segment is started only after the previous one SUCCEEDED on the board
    (terminal result from the board's operation record). A failure, a cancel,
    an unknowable outcome or a lost lease stops the run: later segments are
    never sent, and nothing is replayed. `step()` is called by the ROS layer
    every poll period.
    """
    RUNNING, SUCCEEDED, FAILED, CANCELLED, INDETERMINATE = "running", "succeeded", "failed", "cancelled", "indeterminate"

    def __init__(self, bridge, moves: list[dict], new_goal_id):
        from .core import OpState
        self._op_state = OpState
        self.bridge, self.moves, self.new_goal_id = bridge, moves, new_goal_id
        self.index, self.current, self.state, self.status = 0, None, self.RUNNING, Status.OK
        self.cancel_requested = False

    def cancel(self) -> None:
        self.cancel_requested = True
        if self.current is not None:
            self.bridge.cancel(self.current)

    def step(self) -> str:
        if self.state != self.RUNNING:
            return self.state
        if self.current is None:
            if self.cancel_requested:
                self.state = self.CANCELLED
                return self.state
            if self.index >= len(self.moves):
                self.state = self.SUCCEEDED
                return self.state
            self.current = self.new_goal_id()
            goal = self.bridge.start(self.current, "motion/move_action", self.moves[self.index])
        else:
            goal = self.bridge.poll(self.current)
        if goal.indeterminate:
            self.state, self.status = self.INDETERMINATE, goal.status
        elif goal.done:
            self.status = goal.status
            if goal.state == self._op_state.SUCCEEDED:
                self.index += 1
                self.current = None
                return self.step() if not self.cancel_requested else self._finish_cancel()
            self.state = self.CANCELLED if goal.state == self._op_state.CANCELLED else self.FAILED
        return self.state

    def _finish_cancel(self) -> str:
        self.state = self.CANCELLED
        return self.state

    @property
    def segments_done(self) -> int:
        return self.index
