# Probing, leveling and inputs

A ROS client runs the configured Z probe with `probe/run`, runs the probe's
calibration strategy with `bed_level/run`, and reads endstops and the probe
on the `inputs/state` topic. Both services need control (`control` service)
and `allow_motion = true` (`configuration.md`). None of this has been run on a board
yet.

The probe is the resource `probe/zprobe`. Each configured endstop is an
`input` named after its entry in the `[endstops]` section (`minx` becomes
`minx`, `Z-Min` becomes `z_min`) and lists its axis as parent.

## `probe/run`

Moves one axis toward the probe until it triggers, like `G38.2`/`G30`, and
returns an operation id. Read the result with `operations/get`.

| Field | Meaning |
|---|---|
| `resource_id` | `zprobe` |
| `axis_id` | `x`, `y` or `z` |
| `reverse` | `false`: toward minus (down for Z); `true`: toward plus |
| `speed` | mm/s; 0 uses the configured probe speed |
| `max_travel` | mm; 0 uses the configured `max_travel` |
| `timeout_ms` | 1 000 to 600 000; 0 means 120 000 |

Refusals, before anything moves:

- the axes are not homed: `POSITION_UNKNOWN`;
- the probe is already triggered: `CONFLICT`;
- another probe or strategy is running: `BUSY`.

Outcomes, in the operation record:

| Result | `result.detail` | Axis afterwards |
|---|---|---|
| `SUCCEEDED` | `contact` | Back at the start point |
| `EXPIRED` | `no contact` (travel used up) | Back at the start point |
| `IO_ERROR` | `retract failed` | Where the contact happened |
| `ABORTED` | `halted (limit or fault)` | Stopped; position unknown, home again |
| `CANCELLED` | `cancelled` | Stopped where it was, no retract |
| `TIMEOUT` | `timeout` | Stopped where it was, no retract |

`details` carries `travel_mm`: the distance moved before the contact (or the
travel used), measured before the retract.

## `bed_level/run`

| `operation` | Behaviour |
|---|---|
| `CALIBRATE` | Runs the configured strategy's calibration, the same as `G32`. Succeeds when the strategy's last probe made contact; `FAULTED` with `strategy failed` otherwise |
| `MEASURE`, `APPLY` | Refused with `UNSUPPORTED`: the legacy strategies keep their grid and compensation internal, with no interface to read or apply them separately |

`MEASURE` and `APPLY` stay `UNSUPPORTED` on purpose. What each strategy keeps
internal (checked in `Firmware/src/modules/tools/zprobe/`):

| Strategy | What is private | Public access |
|---|---|---|
| `CartGridStrategy` | the height grid, its size and the compensation | none |
| `DeltaGridStrategy` | the height grid, its radius and the compensation | none |
| `DeltaCalibrationStrategy` | trims and radii (set through the endstop module) | none |
| `ThreePointStrategy` | the three probe points and the plane | `getZOffset(x, y)` only |

Reading or loading a grid would need the strategy headers (shared with
mainstream) to expose it, which the feature-off build must not change. Use
`CALIBRATE` to run a strategy, and the console `M370`, `M374`, `M375`, `M561`
and `M565` to inspect or save a grid until that is done.

`options` must be empty: no strategy parameter is accepted yet.
`timeout_ms` is 1 000 to 600 000 (0 means 120 000). Cancel and timeout stop
the motors at once, without a retract.

While a probe or strategy runs, the command thread is blocked as with
`G30`/`G32`, but control lease renewals and `operations/cancel` are still
handled, and the safety supervisor is armed.

## `inputs/state`

Published at 10 Hz, seven entries per page (see `topics.md`): each
configured endstop, then the probe.

| Field | Meaning |
|---|---|
| `id` | Resource id |
| `active` | Logical state, after the configured inversion (`!`) |
| `raw` | Electrical level of the line |
| `active_high` | `false` when the pin is inverted |
| `debounce_ms` | Configured debounce (`debounce_ms` of `[endstops]` or the probe), used by homing and probing; `active` itself is not debounced |
| `role` | 1 endstop, 2 probe |
| `associated_resource` | Endstop: its axis id |
| `valid`, `age_ms` | Sample validity and age |
| `event_count`, `event_count_valid` | Endstops only: how many times the endstop was seen going from inactive to active since boot (wrapping `uint32`), counted when the board samples the pins. Sampling is as fast as the topic (10 Hz), so a pulse shorter than the sample period is missed; use it to see that an endstop was hit, not to count pulses. `false` for the probe |
| `encoder_count`, `encoder_count_valid` | `false` here (only the filament detector has an encoder count) |

Switch inputs, the kill button and the filament detector are listed as
resources but are not in this topic yet.

If the endstop entries the firmware loaded differ from those read in the
configuration (for example a pin that failed to configure), the board logs a
warning and leaves all endstops out of the resource list and the topic.
