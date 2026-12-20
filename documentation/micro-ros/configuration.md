# micro-ROS configuration

In a micro-ROS build, startup reads the `[micro-ros]` section as soon as
`config.ini` is open, before any machine module is configured. The ROS task
then connects to the micro-ROS Agent named below. This has been tested in
simulation only; no board has run it yet.

The [sample section](../../ConfigSamples/microros.ini) lists every key.
Append it to the machine's configuration; it does not replace the machine
configuration. Existing Smoothieware
modules continue to own motors, heaters, network settings and assigned pins.

Missing `[micro-ros]` means disabled. All control permissions default to false.
An invalid parse returns disabled settings and a diagnostic.

After every module, the configuration override and the boot-time firmware
update check have run, startup decides one mode and prints it as
`INFO: micro-ROS <mode>: <reason>`:

| Mode | When |
|---|---|
| `off` | No `[micro-ros]` section, or `enable = false` |
| `unavailable` | Invalid `[micro-ros]` section, `config.ini` unreadable, or networking not configured |
| `diagnostics` | Machine configuration failed or reported `ERROR:` lines, the boot-time firmware update failed, or resource discovery failed |
| `read-only` | `allow_control = false`, or the hardware random generator failed its health checks |
| `control` | Otherwise; each request is still subject to admission, leases and local safety |

In `diagnostics` mode the board inspects no machine module, because a failed
configuration may have left modules partly built. Discovery lists the machine
as described in the [interface](interface-v1.md#resource-families-and-ids).
These decisions are tested natively; no board has run them yet.

| Setting | Current validation |
|---|---|
| `enable`, `allow_*` | Exactly `true` or `false`; resource permissions require `allow_control=true` |
| `device_name` | 1–32 characters, starts with a lowercase letter, followed by lowercase letters, digits or underscores |
| `agent_address` | Explicit dotted IPv4; first octet must be 1–223. Network-specific address suitability remains unqualified |
| `agent_port` | 1–65535; default 8888 |
| `local_port` | 0–65535; default 0 requests a dynamically assigned port |
| `domain_id` | 0–232, matching context admission and DDS UDP port limits; choose 0–101 for broad host compatibility, subject to host port/participant constraints |
| `client_key` | Unsigned 32-bit integer, decimal or C-style base prefix; enabled configuration requires nonzero |
| `lease_max_ms` | 1–2000 ms; default 1000. The longest lease `control` will grant (a request for a longer or a shorter-than-250 ms lease is `INVALID`). A lease that is not renewed in time ends and, if ROS work is running, halts the machine |
| `loss_policy` | Only `fault_halt`: losing the lease while ROS-started motion, heat or outputs are active halts the machine the way Ctrl-X does (safety task). Not run on a board yet |
| `gpio` | Up to 8 comma-separated `[switch]` names the `gpio` service may use (`outputs.md`); empty by default |

An enabled configuration also requires a device name, Agent address and
networking. A client key must be unique among boards using the same Agent;
the parser cannot detect a remote key collision. The sample address is reserved
for documentation and must be replaced for a live deployment.

Duplicate ROS sections or keys, unknown keys, malformed values and unreadable
input are rejected. Input lines use a capped 512-character buffer; an overlong
line in the ROS section is rejected. Comments start with `#`.

Per-resource policy sections such as `[micro-ros output.coolant]` are rejected
until their policy and module mapping are implemented. Control flags alone
will not authorize an actuator: runtime admission, ownership, configured
resource limits and local safety remain required integration work.

Domain limits follow the [ROS 2 Jazzy domain guidance](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Concepts/Intermediate/About-Domain-ID.rst). Admission does not guarantee that a host has those ports available.

## Building and connection behavior

micro-ROS is compiled only into firmware built with `MICROROS=1` and a pinned
`MICROROS_LIB` archive; ordinary builds are unchanged. In such a build, an
admitted read-only or control configuration starts one low-priority ROS task
once. If the task cannot be created, the module reports itself unavailable
and does not retry.

The task waits for the network link, then pings the Agent. Failed attempts are
retried after 250 ms, 500 ms, 1 s, 2 s and then every 5 s, with a small
per-board offset derived from the client key. Once the Agent answers, the
board opens one session over one UDP socket and checks it every second. Link
loss or a missed check closes the session; the board then reconnects with the
same schedule. If cleanup of a session fails, the task stops connecting until
the next reboot rather than reuse memory that may still be in use.

All endpoints in the interface are created and every service has a handler.
A request that arrives before the command core has started (configuration
not loaded, `ros mode` off) is answered with status `NOT_READY` and its
receipt marked rejected, so it changes no machine state.

This behavior is tested in host fixtures only. It has not yet been verified
on a Smoothieboard.

## Machine control and local commands

A ROS client takes machine control through the `control` service (operation
ACQUIRE) with `allow_control = true` in `[micro-ros]`. Control is a lease: the
client renews it (RENEW) before it runs out, at most `lease_max_ms` (250 to
2000 ms) at a time, and gives it back with RELEASE. If renewals stop arriving,
for example because the network is lost, control ends by itself when the lease
runs out. ACQUIRE is refused while a job is playing, the machine is moving or
a heater is on, or the machine is halted.

Holding control is not enough: each request also needs the permission of
its area, or it is answered `DISABLED`:

| Flag | Requests |
|---|---|
| `allow_motion` | `motion/move`, `motion/home`, `motion/control` RESUME, `motors/control` (except disabling a motor), `probe/run`, `bed_level/run`, `extruders/control` RETRACT and UNRETRACT, `cycles/run` |
| `allow_heaters` | `heaters/control` (except OFF) |
| `allow_outputs` | `outputs/control`, `gpio` WRITE (every write: turning a fan off is not always safer) |
| `allow_tools` | `extruders/control` SET_FACTOR, `tools/control` (`tools.md`) |
| `allow_jobs` | `jobs/control` RUN and RESUME (`jobs-and-configuration.md`) |
| `allow_config` | `config/set` and `config/save` (`jobs-and-configuration.md`) |
| `allow_gcode` | `gcode/send`, one allowlisted compatibility line (`gcode-compatibility.md`) |

Requests that only remove energy pass without the area flag: `motion/control`
HOLD, STOP and FAULT_HALT, `operations/cancel`, `faults/control`, heater OFF
and motor disable.

While a ROS client holds control, local lines that could change the machine
are refused with:

```
error:Busy - a ROS client holds machine control; local command refused. Use 'ros takeover' to end ROS control
```

This applies to the USB and UART consoles, telnet, the web interface's
websocket, playing files, the button box and switch-input commands. Status
queries still work (`?`, `M105`, `M114`, `M115`, `M119`, `M20`, `M27`,
`M503`, `ls`, `cat`, `version`, `mem` and similar), as do `M112` (halt) and
`M999` (clear halt). An upload started before the client took control can
finish. Type `ros takeover` to end ROS control at the machine; `ros` shows the
current state. FTP and HTTP file uploads are not blocked.

Every ROS request carries a key (client session and sequence number). A
request repeated with the same key is not run twice: the firmware returns the
first answer, and `requests/get` returns the outcome of any request from the
last 60 seconds. For lease renewals (control RENEW) only each client's two latest
renewals are kept: an older one answers `HISTORY_EXPIRED`.

If the client loses control
while it has work running (lease runs out, or someone types `ros takeover`), the firmware halts the machine as
Ctrl-X does, within about 10 ms of the loss, and prints why:

```
ALARM: ROS client lost control (lease expired) - machine halted, use M999 to clear
```

`M999` clears the halt. The client is not given control back; it must take
control again. A client that only watches the machine never halts it, and a
job started locally keeps running when that client disconnects.

Board status: not yet run on a board.
