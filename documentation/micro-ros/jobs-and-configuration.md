# Local jobs and configuration

A ROS client lists the G-code files on the SD card with `jobs/list`, runs,
holds, resumes and cancels one with `jobs/control`, and follows it on
`jobs/state`. It reads allowlisted settings with `config/get`, changes them
with `config/set` and writes them to `config.ini` with `config/save`. None
of this has been run on a board yet.

## Jobs

The file is played by the firmware's own player, exactly as the console
`play`, `suspend`, `resume` and `abort` commands do. There is no second file
reader.

### Which files can run

Only files in the root of the SD card, named `/sd/<name>.<ext>`, where:

- the name uses letters, digits, `_`, `-` and single dots, and does not start
  with `.` or `-`;
- the extension is `.g`, `.gc`, `.gcode`, `.nc`, `.ngc` or `.tap` (any case);
- the whole path is at most 96 characters.

Subfolders, `..`, spaces, wildcards, `config.ini` and `flashme.bin` are
never run. The firmware lists the root again before each run, so a file
added or removed through FTP, HTTP or `M28` is seen.

### `jobs/list`

Pages of 8 paths, sorted, at most 32 files. The listing is refreshed every
2 seconds and after each job request, but not while a file is playing (the
SD card is not shared with the player's reader). `generation` changes when
the list changes; a request with a non-zero `generation` that no longer
matches answers `STALE_GENERATION`, so a client can page through one
consistent list. `NOT_READY` before the first listing.

### `jobs/control` (needs `allow_jobs`)

| Operation | Effect |
|---|---|
| `RUN` | Plays `path`. `timeout_ms` 0 means no limit, otherwise 1000 ms to 7 days. Returns the job's operation id |
| `HOLD` | The console `suspend`: the file stops being read, the queue drains, the position and temperatures are saved, heaters are turned off unless `leave_heaters_on` is set, and `after_suspend_gcode` runs |
| `RESUME` | The console `resume`: heaters are restored and awaited, `before_resume_gcode` runs, the position is restored and reading continues |
| `CANCEL` | The console `abort`: the file is closed and the queued lines are discarded. Heaters stay as they are. `operations/cancel` does the same |

`HOLD`, `RESUME` and `CANCEL` name the job by `operation_id`. `HOLD` and
`CANCEL` are allowed even without `allow_jobs`, since they only stop work.

Refusals:

- a path that breaks the rules above, or an unknown operation: `INVALID`;
- a valid name that is not in the current listing: `NOT_CONFIGURED`;
- no SD card, or the file cannot be opened: `IO_ERROR`;
- a job or console play already running, an abort still flushing, another
  ROS operation running, or queued motion not finished: `BUSY`;
- the machine is halted: `FAULTED`.

### When a job ends

A job ends `SUCCEEDED` only when the file has been read to the end **and**
every line it sent has executed: the command queue is empty and the planner
is idle. Reaching the end of the file is not enough. `jobs/state` then shows
`COMPLETE` with `executed_fence_complete` true.

A cancel ends `CANCELLED` once the file is closed and the queue is flushed.
A timeout aborts the file the same way and ends `FAILED` with `TIMEOUT`. A
halt (kill button, `M112`, limit switch, lost control lease) ends it
`ABORTED`; the player closes the file itself.

While a ROS job runs, `motion/move`, `motion/home`, `probe/run`,
`bed_level/run`, `motors/control`, `extruders/control`, `tools/control`,
`cycles/run` and `config/save` answer `BUSY`. Heater and output requests are
still accepted, as console `M104` and `M106` are during a print. Losing the
control lease halts the machine.

### `jobs/state` (2 Hz, reliable)

The last ROS job: `operation`, `path`, `bytes_processed` and `bytes_total`
(from the file size; `progress_known`), and `state`: `RUNNING` (also while
the hold is in progress), `HELD`, `COMPLETE`, `FAILED` or `CANCELLED`.
Nothing is published before the first ROS job.

## Configuration

### Allowlisted settings

| Name | `config.ini` | Kind | Range | Live |
|---|---|---|---|---|
| `motion.default_acceleration` | `[motion control] default_acceleration` | REAL, mm/s² | 1 to 100000 | yes, `M204 S` |
| `planner.junction_deviation` | `[planner] junction_deviation` | REAL, mm | 0 to 10 | yes, `M205 X` |
| `planner.z_junction_deviation` | `[planner] z_junction_deviation` | REAL, mm | -1 (off) to 10 | yes, `M205 Z` |
| `planner.minimum_planner_speed` | `[planner] minimum_planner_speed` | REAL, mm/s | 0 to 1000 | yes, `M205 S` |
| `planner.planner_queue_size` | `[planner] planner_queue_size` | INTEGER, blocks | 8 to 128 | no: restart required |
| `motion.z_axis_max_speed` | `[motion control] z_axis_max_speed` | REAL, mm/min | 1 to 60000 | yes, `M203 Z` (the firmware divides by 60, since `M203` takes mm/s) |
| `motion.x_axis_max_speed`, `motion.y_axis_max_speed` | `[motion control] x_axis_max_speed`, `y_axis_max_speed` | REAL, mm/min | 1 to 600000 | no: restart required |
| `motion.max_speed` | `[motion control] max_speed` | REAL, mm/min | 0 (off) to 600000 | no: restart required |
| `motion.default_feed_rate`, `motion.default_seek_rate` | `[motion control] default_feed_rate`, `default_seek_rate` | REAL, mm/min | 1 to 600000 | no: restart required |
| `motion.mm_per_arc_segment` | `[motion control] mm_per_arc_segment` | REAL, mm | 0 to 100 | no: restart required |
| `motion.mm_max_arc_error` | `[motion control] mm_max_arc_error` | REAL, mm | 0.0001 to 10 | no: restart required |

Nothing else can be read or written through ROS. In particular pins,
clocks, the Ethernet PHY and the network settings are never settable: they
need a restart and a wrong value can make the board unreachable.

### `config/get`

`view` `EFFECTIVE` returns the value the firmware uses now (`source`
`runtime`); `PERSISTED` returns what `config.ini` holds (`source`
`config.ini`), or the firmware default when the key is absent (`source`
`default`). The two differ after a transient change, or after a
restart-required setting was saved and the board not yet restarted.
`limits` holds `min`, `max` and `default`. `restart_required` marks a
setting that only takes effect at boot.

The answer comes from a copy refreshed every 2 seconds and after each
change (not while a file plays). `generation` changes whenever
`config.ini` changes (also through the console `config-set`, FTP or `M28`),
whenever an effective value changes (also through console `M204`/`M205`),
and when a value is staged. A non-zero `expected_generation` that no longer
matches answers `STALE_GENERATION`.

### `config/set` (needs `allow_config`)

`expected_generation` must be the current generation (read it with
`config/get` first); otherwise `STALE_GENERATION`, and nothing changes.

- `TRANSIENT` applies a live setting at once with its G-code line. The file
  is not changed; the value is lost at restart. A restart-required setting
  answers `UNSUPPORTED`.
- `STAGE_FOR_SAVE` keeps the value for `config/save` without applying it.

A wrong kind (for example INTEGER for a REAL setting), a value out of range
or a fraction for an INTEGER setting: `INVALID`. A name not in the table:
the request is rejected `INVALID`.

### `config/save` (needs `allow_config`)

- `STAGED` writes the staged values of `setting_ids`, or of every staged
  setting when the list is empty. A named setting that is not staged:
  `CONFLICT`.
- `EFFECTIVE` writes the current values of `setting_ids` (the list must not
  be empty).

At most 8 settings per save. `expected_generation` must match. Refused with
`BUSY` while a file plays.

Only the chosen keys change. Every other line, comment and section of
`config.ini` is kept, through the same editor as the console `config-set`
(a key that was missing is added at the end of its section, a missing
section at the end of the file; spacing before an inline comment becomes
two spaces).

The file is written so that `config.ini` is always either the old or the
new complete file:

1. the new text is written to `config.tmp`, flushed (`f_sync`) and closed;
2. `config.tmp` is read back and compared;
3. `config.bak` is removed and `config.ini` renamed to `config.bak`;
4. `config.tmp` is renamed to `config.ini`;
5. `config.ini` is read back and compared.

Any failure answers `IO_ERROR` and never success: an absent card, a
read-only or full card, a write, sync, rename or readback failure. Before
step 3 `config.ini` is untouched; if step 4 fails, `config.bak` is renamed
back. If power is lost between steps 3 and 4, the firmware restores
`config.bak` at the next boot, before it reads the configuration, and
prints `micro-ros: restored /sd/config.ini from config.bak after an
interrupted save`. A leftover `config.tmp` is then deleted. After a
successful save `config.bak` holds the previous file.

The save outcome is the request's status (`requests/get`). Staged values
stay staged after a failed save, so the same save can be retried.

## `[micro-ros]` keys

| Key | Default | Meaning |
|---|---|---|
| `allow_jobs` | false | `jobs/control` `RUN` and `RESUME` |
| `allow_config` | false | `config/set` and `config/save` |

Both need `allow_control`. `jobs/list` and `config/get` are read-only and
always answer.
