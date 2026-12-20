# Motor control over micro-ROS

`motors/control` (type `MotorControl`) changes a motor driver's settings from
a ROS client. It exists only in the micro-ROS firmware (`MICROROS=1`) and has
been tested on the build server only, never on a board: the effect on the
drivers is **unverified**. It needs the machine-control lease, and the answer
is a receipt; the result is in `requests/get`.

Motors are named `alpha` to `zeta`, as in the configuration file.

| Operation | Fields used | Result |
|---|---|---|
| `ENABLE` | `enabled` | Turns the driver on or off (and its slave). Turning on without motor power answers `FAULTED`; turning off while the machine moves answers `BUSY`. |
| `SET_CURRENT` | `current_amperes` | Sets the driver current. It must be above zero and at most the driver's configured `max_current`; otherwise `INVALID`, and nothing is written. |
| `SET_MICROSTEPS` | `microsteps` | 1, 2, 4 ... 256 only (other values `INVALID`). Steps/mm is scaled with it, as `M909.1` does, so positions stay the same in millimetres. |
| `SET_OPTIONS` | `options` | Exactly one option, a boolean (`BOOL`, or `INTEGER` 0 or 1) from the table below; anything else is `INVALID`. Applied to the motor and its slave like `M911.3 P<motor> S<code> Z<0\|1>`. Not saved to `config.ini`. |

`SET_OPTIONS` options (TMC2660 and TMC2590 drivers):

| Name | `M911.3` word | Meaning |
|---|---|---|
| `random_off_time` | `S2` | Randomise the chopper off time |
| `double_edge` | `S3` | Step on both edges of the step pulse |
| `step_interpolation` | `S4` | Interpolate microsteps to 256 |
| `cool_step` | `S5` | Enable CoolStep current reduction |
| `passive_fast_decay` | `S6` | Passive fast decay |

The multi-value chopper settings (`S0`, `S1`, stall-guard `S7`) are not offered:
use `M911.3` on the console (`gcode/send` does not allow `M911`).

Rules that apply to every operation:

- Current and microstep changes are refused with `BUSY` while anything is
  moving.
- A slave motor (one that follows another, for example a second Y motor) is
  changed through its master. A request naming the slave answers `CONFLICT`.
  The master and slave are checked together before either is written.
- If a microstep change does not take on one driver of a pair, every driver
  is put back to its old value and the answer is `IO_ERROR`.
- A motor without a TMC driver (external driver) can only be enabled or
  disabled: other operations answer `UNSUPPORTED`.
- `M907` without arguments still reports the currents last set by `M907` or
  the configuration, not those set over ROS.

The `motors/state` topic is declared in the interface but not published yet.
