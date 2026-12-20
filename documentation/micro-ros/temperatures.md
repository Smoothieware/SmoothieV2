# Heaters and temperatures

A ROS client controls the configured `temperature control` modules with the
`heaters/control` service and reads them on the `temperatures/state` topic.
The client must hold control (`control` service) for every operation except
reading the topic. None of this has been run on a board yet.

Each heater is named by its resource id: the module instance name in the
configuration (for example `hotend` or `bed`). Use `info` and the resource
listing to find them.

## `heaters/control`

| `operation` | Fields used | What it does |
|---|---|---|
| `SET_TARGET` (1) | `target_celsius` | Sets the target temperature now |
| `OFF` (2) | none | Turns the heater off (target cleared, output 0) |
| `WAIT` (3) | `target_celsius`, `tolerance_celsius`, `dwell_ms`, `timeout_ms` | Starts a tracked operation that ends when the temperature stays within the band for `dwell_ms` |
| `AUTOTUNE` (4) | `target_celsius`, `tune_cycles` | Starts a tracked PID autotune |
| `SET_PID` (5) | `kp`, `ki`, `kd` | Sets the PID gains in `M301` units (`P`, `I`, `D`), each 0 to 10000 and not all zero. `BUSY` while the heater autotunes. Not saved: set the gains in `config.ini` to keep them |

The receipt only confirms that the board took the request. `WAIT` and
`AUTOTUNE` report their operation id in the receipt; follow them with
`operations/get` (family `heaters/wait` or `heaters/autotune`) and stop them
with `operations/cancel`.

### Targets

- A target is taken literally. Unlike `M104 S1` and `M104 S2`, the values 1
  and 2 are not preset shortcuts; they are refused, because targets must be
  above 2 °C.
- A target must be a finite number between the module's `min_temp` and
  `max_temp`. A value outside that range is refused with `INVALID`; it is
  never clamped silently.
- A read-only sensor (no heater pin, or `readonly`) refuses every write with
  `UNSUPPORTED`; an unknown id is refused with `INVALID`.
- Changing the target or turning the heater off ends any wait on that heater
  with `CONFLICT`.

### Losing control

A heater target set over ROS, a wait or a tune is ROS work. If the client
loses control while any of it is still on (lease runs out, `ros takeover`, or
the client releases control), the board halts as with Ctrl-X: every heater
turns off, and nothing is heated again after `M999` until a client sets a new
target. Turn heaters off before releasing control to avoid the halt.

### Waits

- `target_celsius` must equal the heater's current target; otherwise the wait
  answers `CONFLICT`. Set the target first.
- The temperature must stay within `tolerance_celsius` of the target for
  `dwell_ms` without a break; leaving the band restarts the dwell.
- `timeout_ms` (1 000 to 3 600 000) ends the wait with `TIMEOUT`.
- `dwell_ms` is at most 60 000 and no longer than the timeout. 0 means the
  first valid sample inside the band ends the wait.
- Only one wait per heater; a second answers `BUSY`.
- A sensor fault turns the heater off and ends the wait with `FAULTED`; a
  machine halt ends it with `ABORTED`. These checks run on the board, so they
  still happen when the ROS connection is lost.

### Autotune

- `tune_cycles` is 8 to 20 (0 means 8). One tune runs at a time.
- `timeout_ms` is 1 000 to 3 600 000 (0 means 3 600 000).
- The tune blocks the command thread like `M303`. Control lease renewals and
  `operations/cancel` are still handled while it runs.
- When it completes, the new PID gains stay in memory until reset; they are
  not written to the configuration file.
- When it is cancelled, halted, the sensor fails, it times out, or it uses
  all its cycles without settling (`TIMEOUT`; `M303` would keep those
  "probably inaccurate" gains), the previous gains are put back. In every case the heater is left off.

## `temperatures/state`

Published at 5 Hz, five entries per page (see `topics.md` for pages and
stamps). For each temperature module:

| Field | Meaning |
|---|---|
| `id` | Resource id |
| `sample` | `sensor_msgs/Temperature`; `header.stamp` is board time since boot, `frame_id` is the id, `variance` 0 (unknown) |
| `sample_valid`, `sensor_fault` | `false` / `1` when the sensor gives no valid reading; `sample.temperature` is then 0 |
| `age_ms` | Time since the board sampled the value |
| `target_celsius` | 0 when off |
| `output_fraction` | Heater duty from 0 to 1 |
| `heater_present`, `read_only` | Whether the channel can be heated |
| `min_celsius`, `max_celsius` | Accepted target range |
| `controller_state` | 0 off, 1 regulating, 2 tuning |
| `runaway_state` | 0 not heating, 1 heating up, 2 cooling down, 3 target reached |
| `tune_state` | 0 idle, 1 running |
| `kp`, `ki`, `kd` | Current PID gains in `M301` units (0 for a sensor without a heater) |
