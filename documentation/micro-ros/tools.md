# Extruders, tools, laser, lathe and drilling cycles

A ROS client changes extruder factors and runs firmware retract with
`extruders/control`, selects an extruder and scales the laser with
`tools/control`, and drills one hole with `cycles/run`. All three need
control (`control` service). `tools/state` reports them. None of this has
been run on a board yet.

Each request is turned into what the owning module already does: a legacy
G-code line run on the command thread (`G10`, `G11`, `M200`, `T<n>`,
`G81`/`G82`/`G83`), or the same field write as a legacy command. The
modules keep their own timing, interlocks and halt handling.

## `extruders/control`

The resource is an `extruder`: an `[extruder]` section, under its id
(lowercased; `-`, space and `.` become `_`).

| Operation | Needs | Effect |
|---|---|---|
| `SET_FACTOR` | `allow_tools` | Options `flow_percent` (10 to 500) and/or `filament_diameter_mm` (1 to 4, or 0 to turn volumetric extrusion off). Flow is the `M221 S` multiplier, on the selected extruder only; the diameter is `M200 D... P<tool_id>`. Applied only when the planner is idle |
| `RETRACT` | `allow_motion` | Firmware retract (`G10`) with the configured length, feed and Z lift. A tracked operation |
| `UNRETRACT` | `allow_motion` | Firmware recover (`G11`). A tracked operation |

Refusals, before anything is written:

- an unknown option, a repeated option, a non-numeric value, or a value out
  of range: `INVALID`;
- `flow_percent` on an extruder that is not selected, or `RETRACT`/`UNRETRACT`
  on an extruder that is not selected: `CONFLICT` (legacy `M221`, `G10` and
  `G11` act on the selected extruder);
- `RETRACT`/`UNRETRACT` when the extruder's hotend (the temperature control
  with the same `tool_id`) has no target, or is more than 10 °C below it:
  `CONFLICT` (cold extrusion);
- the planner is busy, or another ROS operation runs: `BUSY`;
- the machine is halted: `FAULTED`.

A retract or unretract ends `SUCCEEDED` when the planner is idle again, and
`tools/state` then shows `retracted`. Cancelling it (`operations/cancel`)
holds the feed, drops the rest of the move and ends `CANCELLED`; the
retract state is then left as it was, since the move may be partial. After
2 minutes it ends `FAILED` with `TIMEOUT`, the same way. A halt ends it
`ABORTED`.

## `tools/control`

| Resource | Operation | Effect |
|---|---|---|
| an extruder id | `SELECT` | Logical tool selection `T<tool_id>`: the extruder and its tool offset become active, as with `T0`/`T1` in G-code. Nothing moves, so it is refused (`BUSY`) while the planner runs |
| `laser` | `SET_POWER` | `power` 0 to 1 is the laser's `M221` scale (100 % at 1). The laser stays proportional to the planned speed and only fires during `G1`/`G2`/`G3` moves, as configured |
| `lathe`, `els` | any | `UNSUPPORTED`: they are reported on `tools/state`, but controlled only locally (their own G-code and buttons) |

Every other combination answers `UNSUPPORTED`. In particular the laser has no
`ARM`, `DISARM` or manual fire through ROS: the console `fire` command stays
a local command. `options` must be empty (`INVALID` otherwise). Both
operations need `allow_tools`.

## `cycles/run`

The resource is `drilling` (the `[drillingcycles]` module). One request is
one hole: the firmware runs `G81` (plain), `G82` (dwell) or `G83` (peck),
then `G80` to leave the cycle mode. Values are in the current work
coordinate system and distance mode (`G90`/`G91`), as for the G-code.
Needs `allow_motion`; the machine must be homed when homing is configured
(`POSITION_UNKNOWN` otherwise).

| Option | Required | Meaning |
|---|---|---|
| `x`, `y` | no | Hole position; the current position when absent |
| `z` | yes | Final depth |
| `r` | yes | Retract plane; must be above `z` |
| `f` | yes | Feed in mm/s (0 to 1000), sent as `F` in mm/min |
| `q` | no | Peck depth (`G83`), above 0 and at most `r - z` |
| `p` | no | Dwell at the bottom in seconds (`G82`), 0 to 60; converted when the module's `dwell_units` is `P` (milliseconds) |

`q` and `p` together are `INVALID`. `timeout_ms` is 1000 to 600000, 0 meaning
2 minutes. The operation ends `SUCCEEDED` when the planner is idle, and
cancels or times out like a retract. The hole's moves are queued when the
request is applied, so a cancel takes effect on the queued moves.

While a retract or a cycle runs, `motion/move`, `motion/home`, `probe/run`
and `bed_level/run` answer `BUSY`, and losing the control lease halts the
machine.

## `tools/state` (10 Hz, 8 entries per page)

Extruders first, then the laser, lathe and ELS, in registry order.

| Field | Meaning |
|---|---|
| `kind` | 1 extruder, 2 laser, 3 lathe, 4 ELS |
| `selected` | Extruders: the active tool |
| `armed` | Always false: there is no arm state |
| `commanded_power` | Laser: the current PWM duty, 0 to 1 (not optical watts) |
| `commanded_speed` | 0: no tool takes a speed command |
| `feedback`, `feedback_valid`, `speed_unit` | Lathe: the spindle speed measured by its encoder, in `rpm`. Invalid for the others |
| `extrusion_factor` | Extruders: flow multiplier times the volumetric multiplier |
| `retracted` | Extruders: the last ROS retract or unretract that completed |
| `interlocks`, `active_fault_ids` | Empty |

`retracted` does not follow `G10`/`G11` sent through G-code.
