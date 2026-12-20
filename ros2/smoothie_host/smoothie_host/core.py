"""Host client logic for Smoothieboard micro-ROS firmware, free of rclpy.

The firmware contract (documentation/micro-ros/interface-v1.md):

* every mutating request carries a RequestKey (client session, sequence);
  the board applies a key at most once and answers a repeat with DUPLICATE;
* the receipt only says whether the request was queued; the outcome comes
  from requests/get, the operation's progress from operations/get;
* after a board reboot (BOOT_CHANGED) or once history is gone
  (HISTORY_EXPIRED) the outcome is unknown: it is reported INDETERMINATE and
  nothing is ever replayed automatically.

The rclpy layer (node.py) only moves dictionaries between this module and
the ROS services; everything with a decision in it lives here and is tested
against a fake board.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import IntEnum
import os
import time
from typing import Callable, Protocol


class Status(IntEnum):
    """smoothie_interfaces/msg/Status (checked against the .msg by the tests)."""
    OK = 0
    PENDING = 1
    INVALID = 2
    NOT_CONFIGURED = 3
    UNSUPPORTED = 4
    NOT_IMPLEMENTED = 5
    DISABLED = 6
    NOT_OWNER = 7
    BUSY = 8
    FAULTED = 9
    EXPIRED = 10
    CAPACITY = 11
    CONFLICT = 12
    STALE_GENERATION = 13
    BOOT_CHANGED = 14
    HISTORY_EXPIRED = 15
    IO_ERROR = 16
    CANCELLED = 17
    ABORTED = 18
    TIMEOUT = 19
    LOCAL_RESET_REQUIRED = 20
    POSITION_UNKNOWN = 21
    NOT_READY = 22


class Ingress(IntEnum):   # Receipt
    QUEUED = 0
    DUPLICATE = 1
    REJECTED = 2


class OpState(IntEnum):   # OperationStatus
    PENDING = 0
    RUNNING = 1
    CANCEL_REQUESTED = 2
    SUCCEEDED = 3
    FAILED = 4
    ABORTED = 5
    CANCELLED = 6


TERMINAL = {OpState.SUCCEEDED, OpState.FAILED, OpState.ABORTED, OpState.CANCELLED}
UNKNOWABLE = {Status.BOOT_CHANGED, Status.HISTORY_EXPIRED}

# Request services that change the machine; everything else is read-only.
MUTATING = {
    "control", "lifecycle", "faults/control", "motion/move", "motion/home", "motion/control",
    "motors/control", "heaters/control", "probe/run", "bed_level/run", "outputs/control", "gpio",
    "extruders/control", "tools/control", "cycles/run", "jobs/control", "config/set", "config/save",
    "gcode/send", "operations/cancel",
}


class ResponseLost(Exception):
    """The request may or may not have reached the board."""


class ReadOnlyError(Exception):
    """A mutating call on a client created read-only (the default)."""


class LeaseLost(Exception):
    """The control lease lapsed or was refused; no actuation is sent."""


class Transport(Protocol):
    def call(self, namespace: str, service: str, request: dict) -> dict: ...


@dataclass(frozen=True)
class RequestKey:
    session: bytes
    sequence: int


_sessions_in_use: set[bytes] = set()


class KeyAllocator:
    """One client session (16 random bytes) and its increasing sequence.

    Two allocators with the same session would make the board treat
    different requests as repeats; that is refused in-process.
    """

    def __init__(self, session: bytes | None = None):
        session = os.urandom(16) if session is None else session
        if len(session) != 16:
            raise ValueError("client session must be 16 bytes")
        if session in _sessions_in_use:
            raise ValueError("client session already in use by another client")
        _sessions_in_use.add(session)
        self.session = session
        self._next = 1

    def next(self) -> RequestKey:
        key = RequestKey(self.session, self._next)
        self._next += 1
        return key

    def close(self) -> None:
        _sessions_in_use.discard(self.session)


@dataclass
class Outcome:
    """What a request did. `indeterminate` means it can no longer be known."""
    key: RequestKey
    status: Status
    queued: bool = False
    operation: int = 0          # OperationId.sequence, 0 = none
    boot_id: bytes = b""
    indeterminate: bool = False
    lease: dict | None = None   # RequestOutcome.lease (control requests)


@dataclass
class Lease:
    boot_id: bytes = b""
    lease_id: int = 0
    epoch: int = 0
    expires_ms: int = 0
    held: bool = False


class BoardClient:
    """One board (one ROS namespace). Read-only unless control_enabled."""

    def __init__(self, transport: Transport, namespace: str, *, control_enabled: bool = False,
                 retries: int = 3, clock: Callable[[], int] | None = None, session: bytes | None = None,
                 sleep: Callable[[float], None] = time.sleep, settle_polls: int = 20, settle_interval_s: float = 0.05):
        self.transport = transport
        self.namespace = namespace
        self.control_enabled = control_enabled
        self.retries = retries
        self.keys = KeyAllocator(session)
        self.clock = clock or (lambda: 0)
        self.boot_id = b""
        self.registry_generation = 0
        self.lease = Lease()
        self.sleep, self.settle_polls, self.settle_interval_s = sleep, settle_polls, settle_interval_s

    # -- read-only -------------------------------------------------------
    def read(self, service: str, request: dict | None = None) -> dict:
        if service in MUTATING:
            raise ReadOnlyError(f"{service} is not a read service")
        last: Exception | None = None
        for _ in range(self.retries):
            try:
                return self.transport.call(self.namespace, service, request or {})
            except ResponseLost as lost:
                last = lost
        raise ResponseLost(f"{service}: no response after {self.retries} attempts") from last

    def refresh_identity(self) -> None:
        info = self.read("info")
        info = info.get("info", info)  # the board nests the fields under "info" (found on the first board run)
        self.boot_id = bytes(info["boot_id"])
        self.registry_generation = int(info["registry_generation"])

    # -- mutating --------------------------------------------------------
    def header(self, key: RequestKey, valid_for_ms: int = 1000) -> dict:
        return {"interface_major": 1, "expected_boot_id": self.boot_id,
                "registry_generation": self.registry_generation,
                "request": {"client_session": key.session, "sequence": key.sequence},
                "lease": {"boot_id": self.lease.boot_id, "lease_id": self.lease.lease_id,
                          "epoch": self.lease.epoch},
                "valid_for_ms": valid_for_ms}

    def submit(self, service: str, fields: dict, *, need_lease: bool = True) -> Outcome:
        """Send once; on a lost response resend the SAME key (never a new one)."""
        if not self.control_enabled:
            raise ReadOnlyError("client is read-only; create it with control_enabled=True")
        if service not in MUTATING:
            raise ValueError(f"{service} is not a mutating service")
        if need_lease and not self.lease_valid():
            raise LeaseLost("no valid control lease; acquire() first")
        key = self.keys.next()
        request = dict(fields, header=self.header(key))
        for _ in range(self.retries):
            try:
                receipt = self.transport.call(self.namespace, service, request)["receipt"]
            except ResponseLost:
                continue
            ingress, status = Ingress(receipt["ingress"]), Status(receipt["status"])
            if ingress == Ingress.REJECTED:
                return Outcome(key, status)
            return Outcome(key, Status.PENDING, queued=True)  # QUEUED, or DUPLICATE of our own send
        # Every response was lost: it may have run. Only requests/get can say.
        return self.lookup(key)

    def lookup(self, key: RequestKey) -> Outcome:
        try:
            reply = self.read("requests/get", {"request": {"client_session": key.session, "sequence": key.sequence},
                                               "expected_boot_id": self.boot_id})
        except ResponseLost:
            return Outcome(key, Status.PENDING, indeterminate=True)
        status = Status(reply["result"]["status"])
        if status in UNKNOWABLE:
            return Outcome(key, status, indeterminate=True)
        if status != Status.OK:
            return Outcome(key, status)
        out = reply["outcome"]
        op = out.get("operation", {})
        result = Status(out["result"]["status"])
        return Outcome(key, result, queued=out.get("admission") == 1, operation=int(op.get("sequence", 0)),
                       boot_id=bytes(op.get("boot_id", b"")), lease=out.get("lease"))

    def settle(self, outcome: Outcome) -> Outcome:
        """Poll requests/get until the board has finished the request.

        The receipt arrives before the board's control task has applied the
        request, so a lookup made at once reads PENDING (seen on the first
        board run: every lease renewal lost its lease that way). Bounded by
        settle_polls; an outcome still PENDING afterwards is returned as is.
        """
        for _ in range(self.settle_polls):
            if outcome.indeterminate or outcome.status != Status.PENDING:
                break
            self.sleep(self.settle_interval_s)
            outcome = self.lookup(outcome.key)
        return outcome

    def operation(self, sequence: int) -> tuple[Status, dict]:
        reply = self.read("operations/get", {"operation": {"boot_id": self.boot_id, "sequence": sequence}})
        return Status(reply["result"]["status"]), reply.get("status", {})

    # -- lease -----------------------------------------------------------
    def lease_valid(self) -> bool:
        return self.lease.held and self.clock() < self.lease.expires_ms

    def acquire(self, duration_ms: int = 1000, label: str = "smoothie_host") -> Outcome:
        if not 250 <= duration_ms <= 2000:
            raise ValueError("lease duration is 250 to 2000 ms")
        outcome = self.submit("control", {"operation": 1, "client_label": label,
                                          "requested_duration_ms": duration_ms}, need_lease=False)
        return self._lease_result(outcome, duration_ms)

    def renew(self, duration_ms: int = 1000) -> Outcome:
        if not self.lease.held:
            raise LeaseLost("no lease to renew")
        outcome = self.submit("control", {"operation": 2, "client_label": "",
                                          "requested_duration_ms": duration_ms}, need_lease=False)
        return self._lease_result(outcome, duration_ms)

    def release(self) -> Outcome:
        outcome = self.submit("control", {"operation": 3, "client_label": "", "requested_duration_ms": 0},
                              need_lease=False)
        self.lease = Lease()
        return outcome

    def _lease_result(self, outcome: Outcome, duration_ms: int) -> Outcome:
        if outcome.queued and not outcome.indeterminate:
            outcome = self.settle(self.lookup(outcome.key))
        lease = outcome.lease or {}
        if outcome.status == Status.OK and not outcome.indeterminate and lease.get("lease_id"):
            # Expiry counted from the host's send time: never later than the board's.
            self.lease = Lease(bytes(lease["boot_id"]), int(lease["lease_id"]), int(lease["epoch"]),
                               self.clock() + duration_ms, True)
        elif outcome.indeterminate and self.lease.held:
            pass  # renewal unknown: keep the old expiry, never extend it
        else:
            self.lease = Lease()  # refused (or acquire unknown): not held
        return outcome


class LeaseKeeper:
    """Renews at a third of the lease; reports loss, never re-acquires by itself."""

    def __init__(self, client: BoardClient, duration_ms: int = 1000):
        self.client = client
        self.duration_ms = duration_ms
        self.last_ok_ms = client.clock()
        self.lost = False

    def tick(self) -> bool:
        if self.lost:
            return False
        now = self.client.clock()
        if not self.client.lease_valid():
            self.lost = True
            self.client.lease = Lease()
            return False
        if now - self.last_ok_ms >= self.duration_ms // 3:
            outcome = self.client.renew(self.duration_ms)
            if outcome.status == Status.OK and not outcome.indeterminate:
                self.last_ok_ms = now
            elif not self.client.lease_valid():
                self.lost = True
        return not self.lost


class EventTracker:
    """operations/events: a skipped sequence or a new overflow means some
    events were missed, so every tracked operation must be re-read."""

    def __init__(self):
        self.last: int | None = None
        self.overflow = 0

    def gap(self, event_sequence: int, overflow_count: int) -> bool:
        missed = (self.last is not None and event_sequence != self.last + 1) or overflow_count > self.overflow
        self.last = event_sequence
        self.overflow = max(self.overflow, overflow_count)
        return missed


# -- actions -------------------------------------------------------------

@dataclass
class ActionSpec:
    service: str
    fixed: dict = field(default_factory=dict)        # discriminator fields and their only value
    zero: tuple = ()                                 # fields that must be zero / empty
    required: tuple = ()                             # fields that must be non-empty
    host_only: tuple = ("timeout_ms",)               # consumed by the host, not forwarded unless the service has it
    forwards_timeout: bool = False


HEATER = {"SET_TARGET": 1, "OFF": 2, "WAIT": 3, "AUTOTUNE": 4}
TOOL = {"SELECT": 1, "ARM": 2, "DISARM": 3, "SET_POWER": 4, "SET_SPEED": 5, "SET_OPTIONS": 6}
JOB = {"RUN": 1, "HOLD": 2, "RESUME": 3, "CANCEL": 4}
LEVEL = {"MEASURE": 1, "APPLY": 2, "CALIBRATE": 3}

ACTIONS: dict[str, ActionSpec] = {
    "motion/move_action": ActionSpec("motion/move", required=("targets",), host_only=()),
    "motion/home_action": ActionSpec("motion/home", required=("axis_ids",), host_only=()),
    "heaters/wait_action": ActionSpec("heaters/control", fixed={"operation": HEATER["WAIT"]},
                                      zero=("tune_cycles",), required=("resource_id",), host_only=(),
                                      forwards_timeout=True),
    "heaters/autotune_action": ActionSpec("heaters/control", fixed={"operation": HEATER["AUTOTUNE"]},
                                          zero=("dwell_ms", "tolerance_celsius"), required=("resource_id",),
                                          host_only=(), forwards_timeout=True),
    "probe/run_action": ActionSpec("probe/run", required=("resource_id", "axis_id"), host_only=()),
    "bed_level/run_action": ActionSpec("bed_level/run", required=("resource_id",), host_only=()),
    "jobs/run_action": ActionSpec("jobs/control", fixed={"operation": JOB["RUN"]}, zero=("operation_id",),
                                  required=("path",), host_only=()),
    # Selecting a tool never arms it or sets power or speed.
    "tools/select_action": ActionSpec("tools/control", fixed={"operation": TOOL["SELECT"]},
                                      zero=("power", "speed", "options"), required=("resource_id",)),
}


def _is_zero(value) -> bool:
    if value is None:
        return True
    if isinstance(value, dict):
        return all(_is_zero(v) for v in value.values())
    if isinstance(value, (list, tuple, bytes, str)):
        return len(value) == 0 or (isinstance(value, bytes) and not any(value))
    return value == 0


def validate_goal(action: str, goal: dict) -> tuple[str, dict, int]:
    """Checks one action goal and returns (service, request fields, host timeout ms).

    Raises ValueError for an unknown action, a contradictory discriminator or a
    non-zero field the action does not use; nothing is forwarded then.
    """
    spec = ACTIONS.get(action)
    if spec is None:
        raise ValueError(f"unknown action {action}")
    goal = dict(goal)
    goal.pop("header", None)
    for name, value in spec.fixed.items():
        if goal.get(name, value) != value:
            raise ValueError(f"{action}: {name} must be {value}, got {goal.get(name)}")
        goal[name] = value
    if action == "bed_level/run_action" and goal.get("operation") not in LEVEL.values():
        raise ValueError(f"{action}: operation must be MEASURE, APPLY or CALIBRATE")
    for name in spec.zero:
        if not _is_zero(goal.get(name)):
            raise ValueError(f"{action}: {name} must be zero or empty for this action")
        goal.pop(name, None)
    for name in spec.required:
        if _is_zero(goal.get(name)):
            raise ValueError(f"{action}: {name} is required")
    timeout = int(goal.get("timeout_ms", 0) or 0)
    if timeout < 0:
        raise ValueError(f"{action}: timeout_ms must not be negative")
    for name in spec.host_only:
        goal.pop(name, None)
    return spec.service, goal, timeout


@dataclass
class Goal:
    uuid: bytes
    action: str
    outcome: Outcome
    state: OpState = OpState.PENDING
    status: Status = Status.PENDING
    cancel_requested: bool = False
    indeterminate: bool = False
    deadline_ms: int = 0
    last: dict = field(default_factory=dict)

    @property
    def done(self) -> bool:
        return self.indeterminate or self.state in TERMINAL


class ActionBridge:
    """Goal UUID -> RequestKey -> OperationId, with terminal results only
    from the board's operation record."""

    def __init__(self, client: BoardClient):
        self.client = client
        self.goals: dict[bytes, Goal] = {}
        self.events = EventTracker()

    def start(self, uuid: bytes, action: str, goal: dict) -> Goal:
        if uuid in self.goals:
            raise ValueError("goal id already used")
        service, fields, timeout = validate_goal(action, goal)
        outcome = self.client.submit(service, fields)
        g = Goal(uuid, action, outcome, deadline_ms=self.client.clock() + timeout if timeout else 0)
        if not outcome.queued and not outcome.indeterminate:
            g.state, g.status = OpState.FAILED, outcome.status        # rejected at ingress
        elif outcome.indeterminate:
            g.indeterminate, g.status = True, outcome.status
        self.goals[uuid] = g
        return g

    def poll(self, uuid: bytes) -> Goal:
        g = self.goals[uuid]
        if g.done:
            return g
        if g.outcome.operation == 0:
            found = self.client.lookup(g.outcome.key)
            if found.indeterminate:
                g.indeterminate, g.status = True, found.status
                return g
            if found.status not in (Status.OK, Status.PENDING) and found.operation == 0:
                g.state, g.status = OpState.FAILED, found.status       # refused when applied
                return g
            g.outcome = found
            if found.operation == 0:
                return g                                                # still queued
        status, op = self.client.operation(g.outcome.operation)
        if status in UNKNOWABLE:
            g.indeterminate, g.status = True, status
            return g
        if status != Status.OK:
            return g
        g.last = op
        g.state = OpState(op["state"])
        g.status = Status(op.get("result", {}).get("status", 0))
        if g.deadline_ms and not g.done and not g.cancel_requested and self.client.clock() >= g.deadline_ms:
            self.cancel(uuid)
        return g

    def cancel(self, uuid: bytes) -> Goal:
        """Requests cancellation; the goal ends CANCELLED only when the board
        reports the operation cancelled (cancel request != cancel complete)."""
        g = self.goals[uuid]
        if g.done or g.cancel_requested:
            return g
        if g.outcome.operation == 0:
            self.poll(uuid)
        if g.outcome.operation == 0 or g.done:
            return g
        self.client.submit("operations/cancel",
                           {"operation": {"boot_id": g.outcome.boot_id or self.client.boot_id,
                                          "sequence": g.outcome.operation}})
        g.cancel_requested = True
        return g

    def on_event(self, event_sequence: int, overflow_count: int, status: dict | None = None) -> list[bytes]:
        """Applies one operations/events message; after a gap re-reads every
        open goal. Returns the goals that were refreshed."""
        refreshed = []
        if self.events.gap(event_sequence, overflow_count):
            for uuid, g in self.goals.items():
                if not g.done:
                    self.poll(uuid)
                    refreshed.append(uuid)
        elif status is not None:
            seq = status.get("operation", {}).get("sequence", 0)
            for uuid, g in self.goals.items():
                if g.outcome.operation == seq and not g.done:
                    g.last, g.state = status, OpState(status["state"])
                    g.status = Status(status.get("result", {}).get("status", 0))
                    refreshed.append(uuid)
        return refreshed
