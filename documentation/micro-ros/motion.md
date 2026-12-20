# Motion, operations and faults over micro-ROS

This page covers the six services that move the machine and follow up on
what it does. They exist only in the micro-ROS firmware (`MICROROS=1`). They
have been built and tested on the build server only, never on a board:
physical motion, hold deceleration and stop timing are **unverified**.

| Service | Type | What it does |
|---|---|---|
| `motion/move` | `Move` | Straight move to absolute machine positions |
| `motion/home` | `Home` | Runs the configured homing for the listed axes |
| `motion/control` | `MotionControl` | `HOLD`, `RESUME`, `STOP`, `FAULT_HALT` |
| `operations/get` | `GetOperation` | State of a move or home started over ROS |
| `operations/cancel` | `CancelOperation` | Same as `STOP` |
| `faults/control` | `FaultControl` | `CLEAR` a latched safety fault |

Every request except `operations/get` needs the machine-control lease (see
`configuration.md`). The answer is a receipt: it says the request was
queued or refused, not that the machine moved. The outcome comes from
`operations/get` or `requests/get`.

## Moving

- Positions are in the machine frame only: `coordinate_frame` must be
  `machine`. Work offsets, G92, inch mode and the G-code feed rate do not
  apply and are not changed by a ROS move.
- Units are SI: metres for X, Y and Z, radians for A, B and C (the firmware
  treats A, B and C as rotary axes in degrees). Speeds are m/s and rad/s.
  When a move mixes linear and rotary axes, all axes finish together.
- Axes are named by their resource ids (`x`, `y`, `z`, `a`, `b`, `c`) and
  must exist in the machine configuration. Each axis may appear once.
- Every check (axis, speed against the configured axis limit, homing when
  `must_be_homed` is set, `max_duration_ms`) runs before anything moves. A
  refused move changes nothing.
- The move is cut into the same segments a G-code line would use, so delta
  and other non-Cartesian machines follow a straight path.
- A move reports `SUCCEEDED` when the planner has run dry after its last
  segment. If later ROS moves are already queued, the report waits for them.

## Feed override and set position

`motion/control` has two more operations (neither is tracked; the receipt
is the answer):

- `SET_FEED_OVERRIDE` (5) sets the feed override in percent (`feed_override_percent`,
  10 to 200), as `M220 S`. It scales the feed of G-code lines and jobs only, not
  the typed `motion/move`. The current value is `feed_override_percent` on
  `motion/state`. `M221` flow stays on `extruders/control` (`set_factor`).
- `SET_POSITION` (6) sets the machine position of the listed axes
  (`targets`, SI units, as `motion/move`) without moving, as `G92.4`. Only
  while the planner is idle and no ROS operation is live (`BUSY` otherwise).
  It does not mark any axis homed. Not run on a board.

## Arcs

`motion/move` also draws arcs in the X-Y plane (G17). Set `arc_direction` to
`ARC_CLOCKWISE` (1) or `ARC_COUNTERCLOCKWISE` (2), give both `x` and `y` as the
end point, and give the absolute centre in `arc_center_x` and `arc_center_y`
(metres, machine frame). Other axes in `targets` move linearly (a helix).
A start equal to the end is a full circle. The start and end radius may differ
by 0.5 mm or 0.1 percent (whichever is larger); the path spirals between them.
The firmware cuts the arc into chords with a 0.01 mm error (the `M` default of
`mm_max_arc_error`), and `linear_speed` applies along the arc, not along the
chord. Everything else (fences, hold, resume, stop, limits, `max_duration_ms`)
is as for a line. A centre that makes the radius zero, a missing axis or a bad
direction answers `INVALID` before anything moves. Not run on a board.

## Homing

`motion/home` runs `G28` with the listed axes (all configured axes when the
list is empty) and reports which axes ended up homed. Homing cannot be
stopped with `STOP` (it answers `UNSUPPORTED`); use `FAULT_HALT`. Any halt
clears the homed state.

## Hold, resume and stop

- `HOLD` decelerates using the firmware's feed hold, inside the current
  block, and keeps the queue. `RESUME` accelerates again.
- `STOP` holds first, then drops the held block and every queued ROS move,
  and takes the current motor positions as the new position. All live ROS
  motion operations end `CANCELLED`.
- `FAULT_HALT` halts the machine at once, as the kill button does. Clear it
  with `M999` or `faults/control CLEAR`.
- Any halt (kill button, `^X`, driver alarm, lease loss) ends live ROS
  operations as `ABORTED`. Nothing is resumed after `M999`.
- `STOP` or `HOLD` on an operation that a halt already ended answers
  `CONFLICT` (it is `ABORTED`; read it with `operations/get`). That is the
  intended answer, not a refusal to stop: the machine is already stopped.
  `FAULT_HALT` on a halted machine is accepted and changes nothing.

## Operation history

The last 16 ROS operations are kept. An older or unknown id answers
`HISTORY_EXPIRED`; an id from an earlier boot answers `BOOT_CHANGED`.

## Not yet provided

The `motion/state` topic is declared in the interface but not published.
