# micro-ROS for Smoothieboard v2

[Configuration](configuration.md) · [Interface](interface-v1.md) · [Topics](topics.md) · [Host](host.md) · [Security](security.md) · [Testing](testing.md) · [Size](size.md)

A firmware build option that lets ROS 2 programs read and drive a
Smoothieboard v2 Prime over Ethernet, through a micro-ROS Agent on a host
computer. Smoothieware keeps running the machine: its planner, heaters,
endstops and safety checks handle every ROS request, as they handle G-code.

**Status: tested in simulation only.** Every service and topic is
implemented and covered by host tests and firmware builds, but none has run
on a Smoothieboard yet. Use it on a bench first, with a physical emergency
stop within reach.

Without `MICROROS=1` the firmware is the same as mainstream Smoothieware v2.

## Quick start

1. Build the locked micro-ROS library once (`tools/microros/jobs/library-gcc10.sh`,
   described in [the jobs README](../../tools/microros/jobs/README.md)). Its
   SHA-256 must match `microros/build-profile.json`, or the firmware build
   stops.
2. Build the firmware, with `MICROROS_LIB` set to the folder that holds
   `libmicroros.a` and `include/`:

   ```
   cd Firmware
   MICROROS=1 MICROROS_LIB=/path/to/uros-lib rake target=Prime -m
   ```

   The same image runs on Prime2660 and Prime2590.
3. Flash it the usual way (see the [firmware README](../../Firmware/README.md)).
4. Append the [`[micro-ros]` sample](../../ConfigSamples/microros.ini) to
   `config.ini`, set `enable = true` and `agent_address` to the host's IPv4
   address. Leave every `allow_*` key false for a read-only first run.
5. On the host, start the Agent (version 2.4.3) and read the board:

   ```
   MicroXRCEAgent udp4 --port 8888
   ros2 run smoothie_host smoothie_host info
   ```

At boot the serial console prints `INFO: micro-ROS <mode>: <reason>`. The
mode should be `read-only`. Set `allow_control = true` and the resource
permissions you need to move to `control`.

## Pages

| Page | Covers |
|---|---|
| [configuration.md](configuration.md) | `[micro-ros]` keys, startup modes, reconnection, local commands while ROS holds control |
| [interface-v1.md](interface-v1.md) | Resource ids, SI units, status codes, leases, lifecycle, size limits |
| [motion.md](motion.md) | Moves, homing, hold, resume, stop, operation history |
| [motors.md](motors.md) | Motor enable and driver settings |
| [temperatures.md](temperatures.md) | Heater targets, waits, autotune |
| [probing.md](probing.md) | Probe, bed leveling, calibration |
| [outputs.md](outputs.md) | Switches, GPIO, voltages, local inputs |
| [tools.md](tools.md) | Extruders, tool change, laser, lathe, drilling cycles |
| [jobs-and-configuration.md](jobs-and-configuration.md) | SD card jobs and the configuration services |
| [gcode-compatibility.md](gcode-compatibility.md) | The opt-in `gcode/send` service |
| [topics.md](topics.md) | Every published topic and its rate |
| [host.md](host.md) | Agent, Python client, actions, CLI |
| [ros2-control.md](ros2-control.md) | Why `ros2_control` is not supported in interface v1 |
| [security.md](security.md) | Trusted network only, what is and is not protected |
| [testing.md](testing.md) | Test inventory, coverage check, what needs a board |
| [size.md](size.md) | Flash and RAM against mainstream |
| [decisions.md](decisions.md) | Pinned sources and why |

## Recovery

micro-ROS changes neither the boot path nor the flash layout. To stop it, set
`enable = false` in `[micro-ros]` (or remove the section) and reboot. To go
back to mainstream firmware, flash a mainstream image the usual way.

While a ROS client holds control, local G-code that could change the machine
is refused. `M112` and `M999` always work, and the `ros takeover` shell
command ends ROS control from the board.

## Troubleshooting

| Symptom | Check |
|---|---|
| Mode `off` | `[micro-ros]` is missing or `enable = false` |
| Mode `unavailable` | The serial console names the invalid key; networking must be enabled in `config.ini` |
| Mode `diagnostics` | The machine configuration, firmware update or resource discovery failed; the console line names which. Fix it and reboot |
| No node on the host | Agent address and port, one Agent and one `domain_id` per board, UDP not blocked. `ros` in the shell shows the mode and whether a client holds control |
| Requests answer `DISABLED` | The matching `allow_*` key is false, or the lifecycle is deactivated |
| Requests answer `NOT_READY` | The command core has not started yet |
| `control` answers `BUSY` | Another client holds control, or a local job or move is running |

The `diagnostics` topic reports configuration, safety, memory and lost
operation events.
