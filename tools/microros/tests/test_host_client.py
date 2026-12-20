"""T15 host client: request keys, lookup, actions, leases, events (pure Python, fake board)."""
from pathlib import Path
import re
import sys
import unittest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "ros2/smoothie_host"))
sys.path.insert(0, str(ROOT / "tools/microros"))

from smoothie_host import core  # noqa: E402
from smoothie_host.core import (ActionBridge, BoardClient, Ingress, LeaseKeeper, LeaseLost, OpState,  # noqa: E402
                                ReadOnlyError, ResponseLost, Status)
import endpoint_manifest  # noqa: E402

IFACE = ROOT / "ros2/smoothie_interfaces"


class FakeBoard:
    """The firmware's contract in miniature: one application per key,
    DUPLICATE for repeats, CONFLICT for a reused key with another payload,
    outcomes in requests/get, operations in operations/get."""

    def __init__(self, boot=b"\x01" * 16):
        self.boot = boot
        self.history = {}        # key -> (payload, outcome)
        self.ops = {}            # sequence -> OperationStatus dict
        self.applied = []        # (service, request) actually applied
        self.calls = 0
        self.next_op = 1
        self.lease = None        # (session, lease_id, epoch)
        self.lose_response = 0   # apply, then lose the reply
        self.lose_request = 0    # lose before applying
        self.history_gone = False
        self.pending_lookups = 0  # the board has not applied the request yet: result PENDING

    def reboot(self):
        self.boot = bytes([self.boot[0] + 1]) * 16
        self.history.clear()
        self.ops.clear()
        self.lease = None

    def finish(self, seq, state):
        self.ops[seq]["state"] = int(state)
        self.ops[seq]["result"] = {"status": int(Status.CANCELLED if state == OpState.CANCELLED else Status.OK)}

    def call(self, namespace, service, request):
        self.calls += 1
        if self.lose_request:
            self.lose_request -= 1
            raise ResponseLost()
        reply = self._handle(service, request)
        if self.lose_response:
            self.lose_response -= 1
            raise ResponseLost()
        return reply

    def _handle(self, service, request):
        if service == "info":
            # the real board nests the fields under "info" next to "result" (first board run)
            return {"result": {"status": Status.OK}, "info": {"boot_id": self.boot, "registry_generation": 7}}
        if service == "requests/get":
            key = (request["request"]["client_session"], request["request"]["sequence"])
            if request["expected_boot_id"] != self.boot:
                return {"result": {"status": Status.BOOT_CHANGED}}
            if self.history_gone or key not in self.history:
                return {"result": {"status": Status.HISTORY_EXPIRED}}
            outcome = self.history[key][1]
            if self.pending_lookups:
                self.pending_lookups -= 1
                outcome = dict(outcome, result={"status": int(Status.PENDING)})
            return {"result": {"status": Status.OK}, "outcome": outcome}
        if service == "operations/get":
            op = request["operation"]
            if op["boot_id"] != self.boot:
                return {"result": {"status": Status.BOOT_CHANGED}}
            if op["sequence"] not in self.ops:
                return {"result": {"status": Status.HISTORY_EXPIRED}}
            return {"result": {"status": Status.OK}, "status": dict(self.ops[op["sequence"]])}
        header = request["header"]
        session, seq = header["request"]["client_session"], header["request"]["sequence"]
        key = (session, seq)
        payload = {k: v for k, v in request.items() if k != "header"}
        if key in self.history:
            if self.history[key][0] != payload:
                return {"receipt": {"ingress": Ingress.REJECTED, "status": Status.CONFLICT}}
            return {"receipt": {"ingress": Ingress.DUPLICATE, "status": Status.OK}}
        if header["expected_boot_id"] != self.boot:
            return {"receipt": {"ingress": Ingress.REJECTED, "status": Status.BOOT_CHANGED}}
        outcome = {"admission": 1, "result": {"status": Status.OK}, "operation": {"boot_id": self.boot, "sequence": 0}}
        lease = header["lease"]
        if service == "control":
            if request["operation"] == 1 and self.lease is None:
                self.lease = (session, 40 + seq, 1)
            elif request["operation"] == 1:
                outcome["result"]["status"] = Status.BUSY       # never a silent steal (ControlAuthority)
            elif request["operation"] == 2 and self.lease and self.lease[1] == lease["lease_id"]:
                pass
            elif request["operation"] == 3:
                self.lease = None
            else:
                outcome["result"]["status"] = Status.NOT_OWNER
            if self.lease and self.lease[0] == session:
                outcome["lease"] = {"boot_id": self.boot, "lease_id": self.lease[1], "epoch": self.lease[2]}
        elif self.lease is None or lease["lease_id"] != self.lease[1]:
            outcome["result"]["status"] = Status.NOT_OWNER
        elif service == "operations/cancel":
            target = request["operation"]["sequence"]
            if target in self.ops:
                self.ops[target]["state"] = int(OpState.CANCEL_REQUESTED)
        else:
            seq_op = self.next_op
            self.next_op += 1
            self.ops[seq_op] = {"operation": {"boot_id": self.boot, "sequence": seq_op}, "state": int(OpState.RUNNING),
                                "result": {"status": Status.PENDING}}
            outcome["operation"]["sequence"] = seq_op
        self.history[key] = (payload, outcome)
        self.applied.append((service, payload))
        return {"receipt": {"ingress": Ingress.QUEUED, "status": Status.OK}}


class Clock:
    def __init__(self):
        self.now = 0

    def __call__(self):
        return self.now


class Boards:
    """Transport routing by namespace (several boards on one host)."""

    def __init__(self, **boards):
        self.boards = boards

    def call(self, namespace, service, request):
        return self.boards[namespace].call(namespace, service, request)


def client(board, clock=None, **kw):
    kw.setdefault("sleep", lambda _s: None)
    c = BoardClient(Boards(b=board), "b", control_enabled=True, clock=clock or Clock(), **kw)
    c.refresh_identity()
    return c


class RequestKeyTests(unittest.TestCase):
    def test_lost_response_is_retried_with_the_same_key(self):
        board = FakeBoard()
        c = client(board)
        c.acquire()
        board.lose_response = 1
        out = c.submit("motion/home", {"axis_ids": ["x"]})
        self.assertTrue(out.queued)
        self.assertEqual(sum(1 for s, _ in board.applied if s == "motion/home"), 1)  # applied once

    def test_every_response_lost_falls_back_to_lookup(self):
        board = FakeBoard()
        c = client(board)
        c.acquire()
        board.lose_response = c.retries
        out = c.submit("motion/home", {"axis_ids": ["x"]})
        self.assertEqual(out.status, Status.OK)
        self.assertNotEqual(out.operation, 0)
        self.assertEqual(sum(1 for s, _ in board.applied if s == "motion/home"), 1)

    def test_boot_change_and_history_expiry_are_indeterminate_and_never_replayed(self):
        for change in ("reboot", "expire"):
            board = FakeBoard()
            c = client(board)
            c.acquire()
            bridge = ActionBridge(c)
            g = bridge.start(b"g1", "motion/home_action", {"axis_ids": ["x"]})
            applied = len(board.applied)
            board.reboot() if change == "reboot" else setattr(board, "history_gone", True)
            board.ops.clear()
            g = bridge.poll(b"g1")
            self.assertTrue(g.indeterminate and g.done, change)
            self.assertIn(g.status, (Status.BOOT_CHANGED, Status.HISTORY_EXPIRED))
            self.assertEqual(len(board.applied), applied, change)

    def test_duplicate_client_key(self):
        board = FakeBoard()
        session = bytes(range(16))
        c = client(board, session=session)
        with self.assertRaises(ValueError):
            BoardClient(Boards(b=board), "b", session=session)   # same session twice in-process
        c.acquire()
        # Another process reusing the key with a different payload: CONFLICT, not a second run.
        key = c.keys.next()
        request = {"axis_ids": ["x"], "header": c.header(key)}
        board.call("b", "motion/home", request)
        request["axis_ids"] = ["y"]
        receipt = board.call("b", "motion/home", request)["receipt"]
        self.assertEqual((receipt["ingress"], receipt["status"]), (Ingress.REJECTED, Status.CONFLICT))
        c.keys.close()

    def test_multiple_boards_have_their_own_keys_and_leases(self):
        a, b = FakeBoard(b"\x05" * 16), FakeBoard(b"\x09" * 16)
        transport = Boards(a=a, b=b)
        clock = Clock()
        ca = BoardClient(transport, "a", control_enabled=True, clock=clock)
        cb = BoardClient(transport, "b", control_enabled=True, clock=clock)
        ca.refresh_identity()
        cb.refresh_identity()
        ca.acquire()
        with self.assertRaises(LeaseLost):
            cb.submit("motion/home", {"axis_ids": ["x"]})
        ca.submit("motion/home", {"axis_ids": ["x"]})
        self.assertEqual([s for s, _ in a.applied], ["control", "motion/home"])
        self.assertEqual(b.applied, [])
        self.assertNotEqual(ca.keys.session, cb.keys.session)

    def test_read_only_by_default(self):
        board = FakeBoard()
        c = BoardClient(Boards(b=board), "b")
        c.refresh_identity()
        with self.assertRaises(ReadOnlyError):
            c.submit("motion/home", {"axis_ids": ["x"]})
        with self.assertRaises(ReadOnlyError):
            c.read("motion/home")
        self.assertEqual(board.applied, [])


class LeaseTests(unittest.TestCase):
    def test_lease_waits_for_the_board_to_apply_the_request(self):
        # board run: the receipt arrives before the request is applied, so the
        # first lookups read PENDING; the lease must still be granted.
        board = FakeBoard()
        c = client(board)
        board.pending_lookups = 3
        outcome = c.acquire(1000)
        self.assertEqual(outcome.status, Status.OK)
        self.assertTrue(c.lease.held)
        board.pending_lookups = 3
        self.assertEqual(c.renew(1000).status, Status.OK)
        self.assertTrue(c.lease.held)

    def test_identity_reads_the_nested_info_reply(self):
        c = client(FakeBoard())
        self.assertEqual(c.registry_generation, 7)
        self.assertEqual(len(c.boot_id), 16)

    def test_renew_and_loss(self):
        board = FakeBoard()
        clock = Clock()
        c = client(board, clock)
        self.assertEqual(c.acquire(900).status, Status.OK)
        keeper = LeaseKeeper(c, 900)
        clock.now = 300
        self.assertTrue(keeper.tick())
        self.assertEqual([r["operation"] for s, r in board.applied if s == "control"], [1, 2])
        # Renewal replies lost (and lookups too): the old expiry still holds, then lapses.
        board.lose_request = 100
        clock.now = 600
        self.assertTrue(keeper.tick())
        self.assertTrue(c.lease_valid())
        clock.now = 1300
        self.assertFalse(keeper.tick())
        board.lose_request = 0
        with self.assertRaises(LeaseLost):
            c.submit("motion/home", {"axis_ids": ["x"]})
        self.assertFalse(keeper.tick())        # never re-acquires by itself
        self.assertEqual([r["operation"] for s, r in board.applied if s == "control"], [1, 2])
        # A refused renewal (local takeover) ends the lease at once.
        clock.now = 2000
        board.lease = None                     # the board expired it too
        self.assertEqual(c.acquire(900).status, Status.OK)
        keeper = LeaseKeeper(c, 900)
        board.lease = (b"other", 99, 2)
        clock.now = 2300
        self.assertFalse(keeper.tick())
        self.assertFalse(c.lease_valid())

    def test_refused_acquire_is_not_held(self):
        board = FakeBoard()
        board.lease = (b"other", 5, 1)
        c = client(board)
        self.assertEqual(c.acquire().status, Status.BUSY)
        self.assertFalse(c.lease_valid())


class ActionTests(unittest.TestCase):
    def test_cancel_request_is_not_cancel_complete(self):
        board = FakeBoard()
        c = client(board)
        c.acquire()
        bridge = ActionBridge(c)
        g = bridge.poll(bridge.start(b"g", "jobs/run_action", {"path": "/sd/a.g"}).uuid)
        self.assertEqual(g.state, OpState.RUNNING)
        g = bridge.cancel(b"g")
        g = bridge.poll(b"g")
        self.assertEqual(g.state, OpState.CANCEL_REQUESTED)
        self.assertFalse(g.done)
        board.finish(g.outcome.operation, OpState.CANCELLED)
        g = bridge.poll(b"g")
        self.assertTrue(g.done)
        self.assertEqual((g.state, g.status), (OpState.CANCELLED, Status.CANCELLED))

    def test_ingress_rejection_ends_the_goal(self):
        board = FakeBoard()
        c = client(board)
        c.acquire()
        board.boot = b"\x07" * 16                # board rebooted, client still has the old boot id
        g = ActionBridge(c).start(b"g", "motion/home_action", {"axis_ids": ["x"]})
        self.assertTrue(g.done)
        self.assertEqual((g.state, g.status), (OpState.FAILED, Status.BOOT_CHANGED))

    def test_event_gap_rereads_open_goals(self):
        board = FakeBoard()
        c = client(board)
        c.acquire()
        bridge = ActionBridge(c)
        g = bridge.start(b"g", "motion/home_action", {"axis_ids": ["x"]})
        bridge.poll(b"g")
        self.assertEqual(bridge.on_event(1, 0), [])
        self.assertEqual(bridge.on_event(2, 0), [])
        board.finish(g.outcome.operation, OpState.SUCCEEDED)
        self.assertEqual(bridge.on_event(4, 0), [b"g"])      # 3 was missed
        self.assertEqual(bridge.goals[b"g"].state, OpState.SUCCEEDED)
        g2 = bridge.start(b"h", "motion/home_action", {"axis_ids": ["y"]})
        bridge.poll(b"h")
        self.assertEqual(bridge.on_event(5, 1), [b"h"])      # overflow counted
        self.assertFalse(g2.done)

    def test_host_timeout_requests_cancel(self):
        board = FakeBoard()
        clock = Clock()
        c = client(board, clock)
        c.acquire(2000)
        bridge = ActionBridge(c)
        bridge.start(b"t", "tools/select_action", {"resource_id": "laser", "timeout_ms": 500})
        bridge.poll(b"t")
        clock.now = 600
        g = bridge.poll(b"t")
        self.assertTrue(g.cancel_requested)
        self.assertEqual([s for s, _ in board.applied][-1], "operations/cancel")

    def test_every_action_rejects_a_mismatched_discriminator(self):
        bad = {
            "motion/move_action": {"targets": []},
            "motion/home_action": {"axis_ids": []},
            "heaters/wait_action": {"resource_id": "hotend", "operation": 4},
            "heaters/autotune_action": {"resource_id": "hotend", "operation": 3},
            "probe/run_action": {"resource_id": "probe", "axis_id": ""},
            "bed_level/run_action": {"resource_id": "lev", "operation": 9},
            "jobs/run_action": {"path": "/sd/a.g", "operation": 4},
            "tools/select_action": {"resource_id": "laser", "operation": 2},
        }
        irrelevant = {
            "heaters/wait_action": {"resource_id": "hotend", "tune_cycles": 3},
            "heaters/autotune_action": {"resource_id": "hotend", "dwell_ms": 100},
            "jobs/run_action": {"path": "/sd/a.g", "operation_id": {"boot_id": b"\x01" * 16, "sequence": 3}},
            "tools/select_action": {"resource_id": "laser", "power": 0.5},
        }
        self.assertEqual(set(bad), set(core.ACTIONS))
        board = FakeBoard()
        c = client(board)
        c.acquire()
        bridge = ActionBridge(c)
        before = len(board.applied)
        for table in (bad, irrelevant):
            for action, goal in table.items():
                with self.assertRaises(ValueError, msg=action):
                    bridge.start(action.encode() + bytes(len(table)), action, goal)
        self.assertEqual(len(board.applied), before)          # nothing forwarded
        self.assertEqual(core.validate_goal("tools/select_action", {"resource_id": "laser", "power": 0, "speed": 0})[1],
                         {"resource_id": "laser", "operation": 1})
        service, fields, _ = core.validate_goal("heaters/wait_action", {"resource_id": "hotend", "target_celsius": 200})
        self.assertEqual((service, fields["operation"]), ("heaters/control", 3))


def fields(path):
    request = path.read_text().split("---")[0]
    names = set()
    for line in request.splitlines():
        line = line.split("#")[0].strip()
        if line and "=" not in line:
            names.add(line.split()[-1])
    return names


class SchemaTests(unittest.TestCase):
    def test_status_codes_match_the_interface(self):
        text = (IFACE / "msg/Status.msg").read_text()
        codes = {m.group(1): int(m.group(2)) for m in re.finditer(r"uint16 ([A-Z_]+)=(\d+)", text)}
        self.assertEqual(codes, {s.name: int(s) for s in Status})
        states = (IFACE / "msg/OperationStatus.msg").read_text()
        for s in OpState:
            self.assertIn(f"uint8 {s.name}={int(s)}", states)

    def test_actions_match_the_manifest_and_services(self):
        self.assertEqual(set(core.ACTIONS), set(endpoint_manifest.HOST_ACTIONS))
        for action, spec in core.ACTIONS.items():
            self.assertIn(spec.service, endpoint_manifest.SERVICE_TYPES, action)
            goal = fields(IFACE / "action" / f"{endpoint_manifest.HOST_ACTIONS[action]}.action")
            service = fields(IFACE / "srv" / f"{endpoint_manifest.SERVICE_TYPES[spec.service]}.srv")
            forwarded = goal - set(spec.zero) - set(spec.host_only)
            self.assertLessEqual(forwarded, service, action)       # every forwarded field exists
            self.assertLessEqual(set(spec.fixed), service, action)

    def test_installed_manifest_copy_matches(self):
        from smoothie_host import manifest
        self.assertEqual(manifest.SERVICE_TYPES, endpoint_manifest.SERVICE_TYPES)
        self.assertEqual(manifest.READ_SERVICES, set(endpoint_manifest.READ_SERVICES))
        self.assertEqual(manifest.HOST_ACTIONS, endpoint_manifest.HOST_ACTIONS)

    def test_rclpy_layer_compiles_and_is_read_only_by_default(self):
        import py_compile
        for name in ("node.py", "manifest.py", "core.py"):
            py_compile.compile(str(ROOT / "ros2/smoothie_host/smoothie_host" / name), doraise=True)
        py_compile.compile(str(ROOT / "ros2/smoothie_host/launch/agent_and_actions.launch.py"), doraise=True)
        node = (ROOT / "ros2/smoothie_host/smoothie_host/node.py").read_text()
        self.assertIn('declare_parameter("control_enabled", False)', node)
        launch = (ROOT / "ros2/smoothie_host/launch/agent_and_actions.launch.py").read_text()
        self.assertIn('DeclareLaunchArgument("control_enabled", default_value="false")', launch)

    def test_mutating_set_matches_the_manifest(self):
        self.assertEqual(core.MUTATING | endpoint_manifest.READ_SERVICES, set(endpoint_manifest.SERVICE_TYPES))
        self.assertFalse(core.MUTATING & endpoint_manifest.READ_SERVICES)


if __name__ == "__main__":
    unittest.main()
