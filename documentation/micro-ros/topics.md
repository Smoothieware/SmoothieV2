# State topics

The board publishes machine state on ROS topics. This page lists what each
topic carries. Every topic in the endpoint list is published.

| Topic | Rate | Status |
|---|---|---|
| `motors/state` | 10 Hz | Published |
| `temperatures/state` | 5 Hz | Published (`temperatures.md`) |
| `state` | 1 Hz and on change, reliable | Machine, session and owner (below) |
| `motion/state`, `joint_states`, `joint_quality` | 20 Hz | Requested positions, fences, feed rate (below) |
| `inputs/state` | 10 Hz | Published: endstops and probe (`probing.md`), switch inputs, kill button and filament detector (`outputs.md`) |
| `outputs/state` | 10 Hz | Published (`outputs.md`) |
| `voltage/state` | 5 Hz | Published (`outputs.md`) |
| `tools/state` | 10 Hz | Published (`tools.md`) |
| `jobs/state` | 2 Hz, reliable | Last ROS job, after the first one (`jobs-and-configuration.md`) |
| `operations/events` | on each operation transition, reliable, depth 8 | Below |
| `diagnostics` | 1 Hz, reliable | Below |

None of this has been run on a board yet.

## Timestamps

Every sample has a `stamp`:

- `monotonic_ms` is the board's uptime clock when the values were read. Use it
  to order samples.
- `snapshot_sequence` goes up by one for each new reading of the machine.
- `time_synchronized` is always `false` in this build, and `ros_time` is zero.
  The micro-ROS library is built without clock synchronization with the Agent.

A sample is marked `stale` when its reading is older than three publish
periods (300 ms for `motors/state`), or when the machine has not been read
yet.

## Pages

A best-effort sample must fit one 1,024-byte UDP packet, so a list of
resources can be split into pages. `motors/state` carries at most 4 motors per
page: six motors arrive as two pages with the same `snapshot_sequence`. Each
page gives `page_index`, `page_count` and `total`. A page that does not arrive
does not mean that a motor disappeared. Rebuild the full list only from pages
that share one `snapshot_sequence`. A machine with no motors still sends one
page with `total` = 0.

## `motors/state`

One entry per configured motor, in the order of the resource list
(`capabilities`). Slave motors are listed too.

| Field | Meaning |
|---|---|
| `id` | Motor id (`alpha` to `zeta`) |
| `parent_id` | The axis or extruder the motor drives. For a slave, the axis of its master |
| `slave` | The motor follows a master motor on the same axis |
| `enabled_command` | Enable output as commanded. `readback_valid` and `enabled_readback` stay `false`: no driver reports it back |
| `current_command_amperes` | Configured driver current. 0 for a plain step/dir driver. No current readback (`current_readback_valid` is `false`) |
| `microsteps_command`, `microsteps_readback` | Microstep setting held by the driver. `microsteps_readback_valid` is `false` (both 0) without a TMC driver |
| `moving` | The step generator is running a move |
| `step_position`, `position_unit` | Steps from the homed position (`steps`) |
| `driver_type` | `tmc2660`, `tmc2590` or `step_dir` |
| `axis_kind` | 0 unknown, 1 linear (x, y, z), 2 rotary (a, b, c, assumed in degrees), 3 extruder |
| `fault_flags` | TMC2660/TMC2590 status from the driver's last periodic readback: bit 0 stall, 1 over-temperature warning, 2 over-temperature shutdown, 3/4 short to ground A/B, 5/6 open load A/B. 0 for a step/dir driver. Unverified-board |

## `state`

Sent once a second and as soon as the machine state, session state, owner
or active operation changes. The firmware samples it every 50 ms on the
command thread.

`machine_state`, checked in this order (the first match wins):

| Code | Name | When |
|---|---|---|
| 0 | `CONFIG_ERROR` | The configuration or resource registry failed to load |
| 1 | `FAULT` | Smoothieware is halted, or the safety supervisor latched a fault |
| 2 | `INACTIVE` | A ROS client holds control but deactivated it (`lifecycle`) |
| 7 | `STOPPING` | A ROS stop is decelerating |
| 6 | `HELD` | ROS motion reached the hold with its plan kept |
| 5 | `HOLDING` | A ROS operation is decelerating to a hold |
| 4 | `RUNNING` | A ROS operation is live, a local job runs, or motion or heating is active |
| 3 | `READY` | None of the above |

`session_state` is 6 (`CONNECTED_ACTIVE`) while a ROS client holds an
active control lease, otherwise 5 (`CONNECTED_INACTIVE`). The other session
states (0 to 4, 7, 8) happen while no session exists, so no sample carries
them. `owner_class` is 0 (none), 1 (a ROS lease, `owner_label` "ros") or 2
(a local job, "local"). `active_operation` is the newest live ROS operation
(sequence 0: none). `active_fault_ids` holds the latched supervisor fault id
(at most one). `event_gap_count` counts `operations/events` records lost
before publication.

## `motion/state`, `joint_states`, `joint_quality`

Positions are SI: metres for linear axes, radians for rotary axes (`a`,
`b`, `c` when configured rotary). `requested_positions` and `joint_states`
carry the last requested machine position of each configured axis.
`step_positions` carries the non-extruder actuators in order, from their
step counters; on a Cartesian machine they match the axes, on other
kinematics they are actuator positions. `queued_blocks` is ROS moves
accepted but not completed (fence difference); `active_blocks` is 1 while
the planner is busy. `linear_feedrate` is the G-code modal feed rate in m/s;
`angular_feedrate` is always 0. `motion_mode` is `absolute_mm`,
`relative_mm`, `absolute_inch` or `relative_inch`, and `compensation_frame`
is `machine`. `feed_override_percent` is the `M220` feed override (100 is
normal).

`joint_states` leaves `velocity` and `effort` empty and its header time at
zero (no time synchronization). `joint_quality` gives, per joint,
provenance `COMMAND` (requested, not measured), `valid` (position known:
homed, or homing not required), `homed`, the sample age, `joint_kind` (0
linear, 1 rotary) and the unit.

## `operations/events`

One event each time an operation record (motion, heater wait or tune,
probe, tool, job, G-code) is created or changes state, at most eight per
publishing pass; later ones follow on the next pass. `event_sequence`
increases by one per event, so a gap shows a lost event (for example a
failed publish). `overflow_count` counts records replaced in the history
before their final state was published. Events are a convenience: use
`operations/get` for the authoritative state of an operation.

## `diagnostics`

Four entries, each with key/value pairs:

| Name | Level | Values |
|---|---|---|
| `configuration` | OK, or ERROR when not loaded | `registry_generation`, `config_generation` |
| `safety` | OK, or ERROR when halted or faulted | `fault_id` |
| `memory` | OK, or WARN when the lowest free heap fell under 4096 bytes or the ROS task stack has under 512 bytes left | `heap_free`, `heap_min`, `ros_stack_free` (bytes) |
| `operation_events` | OK, or WARN after a lost event record | `overflow_count` |

The board sends at most four entries of at most four values, with names up
to 32 characters, messages up to 32, `hardware_id` up to 16 (`smoothieboard`),
and keys and values up to 24 (values are decimal integers).
