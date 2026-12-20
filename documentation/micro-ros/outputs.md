# Outputs, GPIO, voltages and local inputs

A ROS client switches the configured `[switch]` outputs with `outputs/control`
and the assigned GPIO with `gpio`, and reads them on `outputs/state`. Voltage
monitors are published on `voltage/state`; switch inputs, the kill button and
the filament detector on `inputs/state`. Both services need control (`control`
service) and `allow_outputs = true` (`configuration.md`). None of this has
been run on a board yet.

## `outputs/control`

The resource is an `output`: a `[switch]` section with an output pin, under
its id (`configuration` names are lowercased, `-`, space and `.` become `_`).

| Operation | Effect |
|---|---|
| `SET_DIGITAL` | `digital_value` true: a digital output goes high (or low when inverted with `!`); a PWM output goes to its configured ON value (`default_on_value`, or the sigma-delta `startup_value`). False: zero output |
| `SET_POWER` | PWM outputs only: `power` 0 to 1, converted once to the pin's resolution. 0 is zero physical output, also on hardware PWM |

Refusals, before anything is written:

- a digital output with `SET_POWER`: `UNSUPPORTED`;
- `power` below 0, above 1, NaN or infinite, or an unknown operation: `INVALID`;
- an output driven by a `[temperature switch]` (a local cooling rule): `CONFLICT`. The rule keeps ownership, so ROS cannot turn off required cooling;
- the machine is halted: `FAULTED`. Outputs keep their halt state until the local reset (`M999`);
- an unknown id: `NOT_CONFIGURED`.

A write sets the pin and the switch state together. Legacy `M` codes, the
`switch` console command and `outputs/state` therefore agree.

Legacy behavior kept: on a hardware-PWM switch, the legacy OFF command
(`output_off_command`, the `switch` command with `off`) writes `startup_value`,
which is the idle level. ROS OFF writes 0 %. In micro-ROS builds the
`switch ... value` command now reports the real on/off state on hardware-PWM
switches. Before, it always reported off.

## `gpio`

`[micro-ros] gpio` lists up to 8 `[switch]` names that the `gpio` service may
use, for example `gpio = led1, aux_out`. There is no way to name a raw pin
such as `PA0`. Pin ownership comes from the switch section itself: a pin that
another module already owns makes that switch fail to load. A listed name
that is not a loaded digital output switch is reported at boot
(`WARNING: micro-ros: gpio '...' is not a configured digital output switch`)
and answered `NOT_CONFIGURED`. A switch on a pin that the ADC3 voltage
monitors, SPI1/SPI2 or USART1/USART2 drivers can take (PC0, PF4, PF6, PF8,
PF10, PH5, PA5, PA6, PB5, PB13 to PB15, PE5, PE6, PE12, PD8, PB8, PB9, PB11,
PH14) is refused the same way, with a warning. Those drivers do not check pin
ownership, and voltage monitors are configured after the switches. A switch driven by a temperature switch
answers `CONFLICT`, as in `outputs/control`.

| Operation | Effect |
|---|---|
| `WRITE` | Queued like `SET_DIGITAL` with `value` |
| `READ` | Answered at once, without a lease: `receipt.status` OK and `receipt.detail` `value=0` or `value=1` (the commanded level) |

## `outputs/state` (10 Hz, 8 entries per page)

| Field | Meaning |
|---|---|
| `kind` | `DIGITAL` or `PWM` (hardware or sigma-delta) |
| `commanded_digital`, `commanded_power` | Switch state and the pin's current duty, 0 to 1 |
| `feedback_value`, `feedback_valid` | Always invalid: no loopback input is configured |
| `owner_class` | 1 ROS (the output still holds what ROS last wrote), 2 local (G-code, console, startup), 3 rule (temperature switch) |
| `local_rule_owned` | A temperature switch drives this output |
| `safe_digital`, `safe_power` | What a halt applies (`halt_setting`); `safe_power` is -1 when the switch has `ignore_on_halt` |
| `fault` | 0 |

## `voltage/state` (5 Hz, 8 entries per page)

One entry per configured voltage monitor (the first 8), sampled every 200 ms
on the command thread.

| Field | Meaning |
|---|---|
| `volts` | ADC3 reading times the configured divider scale; 0 when invalid |
| `valid` | The ADC read succeeded |
| `scaling_provenance` | `config voltage_monitor scale` |
| `undervoltage`, `power_state` | For `vmotor` only: below 6 V is off (`power_state` 1) with `undervoltage`, otherwise on (2), the same threshold the TMC driver check uses. Other monitors report 0 (unknown) |
| `overvoltage` | Always false: no upper limit is configured |
| `reference_kind` | 0: ADC3 with a nominal 3.3 V reference through an external divider (not calibrated against VREFINT) |

## Local inputs on `inputs/state`

| Input | `id` | `role` | Notes |
|---|---|---|---|
| `[switch]` without an output pin | its id | 4 button | Pin level and inversion |
| Kill button | `kill_button` | 4 button | The button pin; it stays a local control |
| Filament detector | `filament_detector` | 3 filament | The bulge switch if fitted, else the detector pin; `encoder_count` is the raw wrapping pulse count when an encoder pin is fitted, not a consumed length |

Kill button, button box, MPG and display keys stay local controls. ROS can
read them but cannot defeat them. A latched kill stays latched until it is
released locally.
