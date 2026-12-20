#!/usr/bin/env python3
"""Whole-job ni-vm check: ARM rcl node lifecycle against a native DDS Agent.

Run in a private network namespace with loopback enabled. Semihosting FIFOs
substitute only for test transport I/O; this is not FreeRTOS Ethernet or board
qualification. The supplied ARM library/headers must be one recorded build.
"""
import argparse
from collections import deque
import hashlib
import json
import re
import os
from pathlib import Path
import select
import signal
import socket
import struct
import sys
import subprocess
import tarfile
import tempfile
import threading
import time
from check_allocator_target import build_fixture


class PacketBridge:
    def __init__(self, work, port):
        self.port = port
        self.stop = threading.Event()
        self.error = None
        self.counts = dict(opens=0, closes=0, sent=0, received=0)
        self.udp = None
        self.lifetimes = []
        self.opened_at = None
        for name in ("bridge-request", "bridge-response"):
            os.mkfifo(work / name, 0o600)
        self.request = os.open(work / "bridge-request", os.O_RDWR | os.O_NONBLOCK)
        self.response = os.open(work / "bridge-response", os.O_RDWR | os.O_NONBLOCK)
        self.thread = threading.Thread(target=self.serve, daemon=True)

    def read_exact(self, length):
        data = bytearray()
        deadline = time.monotonic() + 5
        while len(data) < length:
            if self.stop.is_set() or time.monotonic() >= deadline:
                raise RuntimeError("packet bridge request interrupted or incomplete")
            if select.select([self.request], [], [], 0.2)[0]:
                data.extend(os.read(self.request, length - len(data)))
        return bytes(data)

    def serve(self):
        try:
            while not self.stop.is_set():
                if not select.select([self.request], [], [], 0.2)[0]:
                    continue
                command, length, timeout = struct.unpack("<cHI", self.read_exact(7))
                if length > 1024 or timeout > 10000:
                    raise RuntimeError("unbounded emulator transport request")
                status, payload = 0, b""
                if command == b"O":
                    if self.udp is not None:
                        raise RuntimeError("transport opened twice without close")
                    self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                    self.udp.bind(("127.0.0.1", 0))
                    self.udp.connect(("127.0.0.1", self.port))
                    self.counts["opens"] += 1
                    self.opened_at = time.monotonic()
                elif command == b"C":
                    if self.udp is None:
                        raise RuntimeError("transport closed without ownership")
                    self.udp.close()
                    self.udp = None
                    self.counts["closes"] += 1
                    self.lifetimes.append(time.monotonic() - self.opened_at)
                elif command == b"W" and self.udp is not None:
                    status = self.udp.send(self.read_exact(length))
                    self.counts["sent"] += 1
                elif command == b"R" and self.udp is not None:
                    if select.select([self.udp], [], [], timeout / 1000)[0]:
                        payload = self.udp.recv(65536)
                        self.counts["received"] += 1
                        if len(payload) > length:
                            payload, status = b"", 0xffffffff
                        else:
                            status = len(payload)
                else:
                    raise RuntimeError("invalid emulator transport state or command")
                response = struct.pack("<IQ", status, time.monotonic_ns() // 1000000) + payload
                if os.write(self.response, response) != len(response):
                    raise RuntimeError("partial bridge response")
        except Exception as error:
            if not self.stop.is_set():
                self.error = str(error)

    def close(self):
        self.stop.set()
        self.thread.join(12)
        if self.thread.is_alive():
            raise RuntimeError("packet bridge did not stop; retain its file descriptors until process exit")
        if self.udp is not None:
            self.udp.close()
        os.close(self.request)
        os.close(self.response)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--headers", type=Path, required=True)
    parser.add_argument("--library", type=Path, required=True)
    parser.add_argument("--library-sha256", required=True)
    parser.add_argument("--agent-archive", type=Path, required=True)
    parser.add_argument("--graph", action="store_true",
                        help="Create all declared entities without executor or machine handlers")
    parser.add_argument("--check-cancel-status", action="store_true",
                        help="Reject waiting for a success STATUS the pinned Agent never sends for cancel-data")
    parser.add_argument("--entity-fault", choices=("init", "service_fini", "publisher_fini"))
    parser.add_argument("--context-fault", choices=("node", "clock", "shutdown", "context"))
    parser.add_argument("--wait-set", action="store_true", help="Check explicit service wait-set ownership")
    parser.add_argument("--wait-set-fault", choices=("init_retry", "init_quarantine", "fini", "wait_once"))
    args = parser.parse_args()
    if args.wait_set_fault and not args.wait_set:
        parser.error("wait-set faults require --wait-set")
    if args.wait_set and (not args.graph or args.entity_fault or args.context_fault):
        parser.error("--wait-set requires a graph without other fault injection")
    if args.context_fault and (args.graph or args.check_cancel_status):
        parser.error("context-finalizer checks run without graph or cancel-status checks")
    if args.entity_fault and not args.graph:
        parser.error("entity fault injection requires --graph")
    if args.check_cancel_status and not args.graph:
        parser.error("cancel-status check requires --graph")
    if {name for _, name in socket.if_nameindex()} != {"lo"}:
        raise RuntimeError("Agent test requires a private loopback-only network namespace")
    pinned_agent = "39e8e1a1ccc5b78957fc5dbf10e148e85662ff3e515c48e3141162846bab4412"
    for path, expected in ((args.library, args.library_sha256), (args.agent_archive, pinned_agent)):
        if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            raise RuntimeError(f"candidate runtime input changed: {path}")
    root = Path(__file__).resolve().parents[3]
    with tempfile.TemporaryDirectory(dir=os.environ["MICROROS_TEST_TMP"]) as directory:
        work = Path(directory)
        install = work / "agent"
        install.mkdir()
        with tarfile.open(args.agent_archive) as archive:
            archive.extractall(install, filter="data")
        executable = work / "context.elf"
        graph = None
        cycles = 1 if args.entity_fault or args.context_fault or args.wait_set_fault else 5 if args.graph else 1000
        if args.graph:
            sys.path.insert(0, str(root / "tools/microros"))
            from render_entity_table import render
            graph = render(work / "RosEndpointTable.inc")
        build_fixture(root, args.headers, args.library, executable, "graph" if args.graph else "agent",
                      check_cancel_status=args.check_cancel_status, entity_fault=args.entity_fault, context_fault=args.context_fault, wait_set=args.wait_set, wait_set_fault=args.wait_set_fault)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reserved:
            reserved.bind(("127.0.0.1", 0))
            port = reserved.getsockname()[1]
        environment = dict(os.environ, LD_LIBRARY_PATH=str(install / "lib"))
        agent = subprocess.Popen([str(install / "bin/MicroXRCEAgent"), "udp4", "-p", str(port),
                                  "-m", "dds", "-v", "4"], stdout=subprocess.PIPE,
                                 stderr=subprocess.STDOUT, text=True, env=environment)
        running = threading.Event()
        agent_lines = deque(maxlen=200)

        def collect_agent():
            for line in agent.stdout:
                agent_lines.append(line.rstrip())
                if "running" in line.lower():
                    running.set()

        reader = threading.Thread(target=collect_agent, daemon=True)
        reader.start()
        bridge = None
        try:
            if not running.wait(15):
                raise RuntimeError("DDS Agent did not report startup: " + "\n".join(list(agent_lines)[-20:]))
            bridge = PacketBridge(work, port)
            bridge.thread.start()
            print(json.dumps({"type": "progress", "stage": "agent_node_lifecycle",
                              "message": f"Running {cycles} ARM node/graph lifecycle cycles against the DDS Agent", "graph": graph}), flush=True)
            result = subprocess.run(["qemu-system-arm", "-M", "mps2-an500", "-cpu", "cortex-m7",
                                     "-nographic", "-semihosting-config", "enable=on,target=native",
                                     "-kernel", str(executable)], cwd=work, text=True,
                                    capture_output=True, timeout=900 if args.entity_fault == "init" else 300 if args.graph else 120)
            if bridge.error or result.returncode:
                raise RuntimeError(f"ARM context exited {result.returncode}; bridge={bridge.error}; "
                                   f"{result.stdout}{result.stderr}\n" + "\n".join(list(agent_lines)[-30:]))
            quarantined = bool(args.context_fault) or args.entity_fault in {"service_fini", "publisher_fini"} or args.wait_set_fault in {"init_quarantine", "fini"}
            expected_closes = (1 if args.context_fault in {"shutdown", "context"} else
                               0 if quarantined else cycles)
            if (bridge.counts["opens"] != cycles or bridge.counts["closes"] != expected_closes or
                    not bridge.counts["sent"] or not bridge.counts["received"]):
                raise RuntimeError("incomplete Agent lifecycle traffic: " + str(bridge.counts))
            memory = re.search(r"ros_memory high_water_bytes=(\d+) peak_segments=(\d+)", result.stdout + result.stderr)
            if graph and not memory:
                raise RuntimeError("graph check did not report RosMemory statistics; qemu output: " + (result.stdout + result.stderr)[-2000:])
            print(json.dumps({"type": "result", "check": "arm_rcl_context_native_dds_agent",
                              "cycles": cycles, "graph": graph, "traffic": bridge.counts, "status": "passed",
                              "arena_high_water_bytes": int(memory.group(1)) if memory else None,
                              "arena_peak_segments": int(memory.group(2)) if memory else None,
                              "entity_fault": args.entity_fault, "context_fault": args.context_fault, "wait_set": args.wait_set, "wait_set_fault": args.wait_set_fault, "quarantined": quarantined,
                              "connection_seconds": bridge.lifetimes, "synthetic_transport": True}))
        finally:
            try:
                if bridge:
                    bridge.close()
            finally:
                if agent.poll() is None:
                    agent.send_signal(signal.SIGINT)
                try:
                    agent.wait(10)
                except subprocess.TimeoutExpired:
                    agent.kill()
                    agent.wait()
                reader.join(2)
                print(json.dumps({"type": "summary", "agent_exit": agent.returncode,
                                  "agent_log_tail": list(agent_lines)[-12:]}))


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, ValueError, KeyError, subprocess.TimeoutExpired, tarfile.TarError) as error:
        print(json.dumps({"type": "error", "message": str(error)}))
        raise SystemExit(1)
