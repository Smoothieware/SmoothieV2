# Host side: Agent, client and actions

The board speaks micro-ROS (XRCE-DDS over UDP) to a **Micro XRCE-DDS
Agent** on a host computer; the Agent puts the board's services and topics
on the host's ROS 2 graph. `ros2/smoothie_host` adds a client library, a
read-only CLI and an action facade.

Status: the Agent build and its smoke tests ran on the build machine; the
client logic is tested against a simulated board. On a Prime board
(2026-11-26) the client, the `Move` action and the trajectory server ran; the
other actions, the parameter bridge, the temperature converter and the URDF
generator have not (**unverified**). See `testing.md`.

## The Agent

Pinned version: Micro XRCE-DDS Agent **2.4.3**, the version the firmware's
middleware lock (`microros/sources.lock.yaml`) was built against. Build
it from that tag (`cmake .. && make`), or use the `micro_ros_agent`
package of the same ROS 2 distribution, then start it for one board:

```
MicroXRCEAgent udp4 --port 8888
```

**Apply `microros/agent-patches/agent-replier-history.patch` before building**
(`patch -p1` in the Agent source). The unmodified Agent 2.4.3, including the
packaged `micro_ros_agent` if it carries the same code (**unverified**), keeps
one pending request per service, so two clients calling one service at the same
time lose requests and wait for their timeout. The patched Agent built on the
build machine from the pinned sources on 2026-11-26 (job
`16a5867e5f0f4425b96b26512d27d43b`) and ran against a Prime board.

The board connects to `agent_address:agent_port` from `[micro-ros]` in
`config.ini` (`configuration.md`). Use one Agent and one ROS domain
(`domain_id`) per board: the firmware creates its endpoints at the root of
the graph (`/info`, `/control`, `/motion/move`, ...), with `device_name`
only naming the node, so two boards in one domain would collide.

Recorded build evidence (build machine, not a board): Agent 2.4.3 built in
job 7ccca87a4a51410db31bbe4c5fe84e32, archive SHA-256
`357330e2bf3def0654ca1f3486090502460f3b24ec1960b676763ada5bd67184`;
rebuilt from the same pinned sources on 2026-11-20 in job
35fbe49f33fb4f2ca1fa69f1add67a0e, archive SHA-256
`39e8e1a1ccc5b78957fc5dbf10e148e85662ff3e515c48e3141162846bab4412` (the install tarball is not
byte-reproducible, so its hash differs; the graph check pins this one);
`--help`, UDP start and stop, a native XRCE client ping and the firmware's
ARM node lifecycle against that Agent all passed (see the T15 entry in the
changelog). Network safety: `security.md`.

## The client library (`smoothie_host.core`)

Plain Python, usable without ROS for tests; `smoothie_host.node` connects
it to rclpy.

- **Read-only by default.** `BoardClient(transport, namespace)` only calls
  read services (`info`, `capabilities`, `requests/get`,
  `operations/get`, `config/get`, `jobs/list`). Mutating calls need
  `control_enabled=True` and a lease.
- **Request keys.** Each client has a random 16-byte session and an
  increasing sequence. A lost response is resent with the **same** key; the
  board applies a key once and answers repeats with `DUPLICATE`. When every
  attempt is lost the client asks `requests/get` what happened.
- **Never replayed.** If the board restarted (`BOOT_CHANGED`) or forgot the
  request (`HISTORY_EXPIRED`), the outcome is reported *indeterminate*.
  The client does not send it again; the caller decides.
- **Lease.** `acquire(duration_ms)` (250 to 2000 ms), and `LeaseKeeper`
  renews at a third of the duration. An unknown renewal keeps the old
  expiry, a refused one ends the lease at once, and a lost lease is never
  re-acquired automatically (the board halts the machine when it lapses).
- **Events.** `EventTracker` flags a skipped `operations/events` sequence
  or a higher overflow count; the action bridge then re-reads every open
  operation. (The firmware does not publish `operations/events` yet, so
  the bridge polls `operations/get`.)

## Actions (`smoothie_actions`)

Started only with `control_enabled:=true`; refuses to serve otherwise.

| Action | Type | Board service | Fixed fields |
|---|---|---|---|
| `motion/move_action` | Move | `motion/move` | needs `targets` |
| `motion/home_action` | Home | `motion/home` | needs `axis_ids` |
| `heaters/wait_action` | HeaterWait | `heaters/control` | `operation` WAIT; `tune_cycles` 0 |
| `heaters/autotune_action` | HeaterAutotune | `heaters/control` | `operation` AUTOTUNE; `dwell_ms`, `tolerance_celsius` 0 |
| `probe/run_action` | Probe | `probe/run` | needs `resource_id`, `axis_id` |
| `bed_level/run_action` | Level | `bed_level/run` | `operation` MEASURE, APPLY or CALIBRATE |
| `jobs/run_action` | RunJob | `jobs/control` | `operation` RUN; `operation_id` empty |
| `tools/select_action` | SelectTool | `tools/control` | `operation` SELECT; `power`, `speed`, `options` empty |

A goal with a contradictory discriminator or a non-zero unused field is
rejected before anything is sent. Selecting a tool never arms it.

- The goal maps goal UUID to request key to board operation; its result is
  taken only from the board's operation record.
- **Cancelling is two steps.** A ROS cancel sends `operations/cancel`; the
  goal stays active (`CANCEL_REQUESTED`) until the board reports the
  operation `CANCELLED`, which can take a deceleration or a cooling step.
- `timeout_ms` of SelectTool is a host timeout: when it passes the bridge
  requests cancellation.
- An indeterminate outcome or a lost lease ends the goal ABORTED with the
  status that explains it.

## CLI and launch

```
ros2 run smoothie_host smoothie_host info          # read-only
ros2 launch smoothie_host agent_and_actions.launch.py \
    agent:=/path/to/MicroXRCEAgent port:=8888 control_enabled:=true
```

## `ros2_control`

Not supported in interface v1; see `ros2-control.md`.

## Host bridges (no firmware cost)

`smoothie_host/bridges.py` holds three ROS-independent helpers, tested against a fake board
(`test_host_bridges.py`). They send nothing by themselves; the ROS layer calls them.

* `ParameterBridge`: ROS parameters backed by `config/get`, `config/set` and `config/save`. Only the names you give it
  are exposed, and the firmware allowlist stays the authority (a refused value comes back as the board's status).
  A restart-only key is staged (`stage=True`) and written by `save`.
* `trajectory_to_moves`: a joint trajectory becomes one `motion/move` request per segment (speed from the fastest
  joint, `max_duration_ms` from the segment time). Anything unsendable (non-increasing times, non-finite values,
  unmapped joint, more than 6 joints) raises `ValueError` and nothing is produced. This is the conversion a
  `FollowJointTrajectory` action server or `ros2_control` would call; the action server itself is not written.
* `temperature_sample` and `build_urdf`: `sensor_msgs/Temperature` content from a `temperatures/state` row, and a
  REP-103 URDF (prismatic, revolute or continuous joints). Limited joints need `max_velocity` and `max_effort` from you;
  the board does not report them and they are never invented. `diagnostics` already uses `diagnostic_msgs/DiagnosticArray`.
