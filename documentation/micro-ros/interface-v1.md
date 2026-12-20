# micro-ROS interface, version 1

The interface contract (names, types, fields and limits) is frozen as version
1. Every service has a handler and every topic a publisher in the firmware.
Each behavior is tested in simulation (see [testing](testing.md)); none has
run on a Smoothieboard yet.

The draft describes 26 board-side services and 13 publishers, plus host-side
actions. Services represent configured machine capabilities such as motion,
heaters, inputs and outputs; availability must ultimately come from the running
machine's configuration. A service receipt is intended to acknowledge ingress,
not physical completion. The planned request and operation lookups distinguish
admission, execution and completion. None of those behaviors is implemented yet.

`microros/endpoint-registry.json` declares the endpoint profiles;
`microros/endpoint-manifest.json` is generated from that registry, the schemas
and measured codec sizes. Interface version 1 is frozen: the manifest is
marked `qualified` because every endpoint has a measured maximum size within
its transport budget and every schema reference resolves. Its per-endpoint
`schema_closure_sha256` covers reachable local and standard message source
files from the locked dependencies. These source digests are not ROS type
hashes and do not establish host-to-board type compatibility. A frozen contract does not mean the endpoints exist on the board: ROS
entities, allocation limits and runtime communication are still unverified.
The `host_actions` list records the eight planned host action names, types and
source-closure digests; it does not mean an action server exists.

## Resource families and ids

`capabilities` (ListResources) lists the configured machine as resources. Each
resource is identified by its family and id; the same id may appear in two
families (the usual `extruder` and `temperature` named `hotend`). Each control
service acts on one family, so its `resource_id` is looked up in that family.

| Family | Source in the configuration | Ids | Services |
|---|---|---|---|
| `axis` | Robot actuators that drive an axis | `x`, `y`, `z`, `a`, `b`, `c` | `motion/*` (`AxisTarget.resource_id`), `probe/run` (`axis_id`) |
| `motor` | Robot actuators, including slaved and extruder motors | `alpha` … `zeta` | `motors/control` |
| `temperature` | `[temperature control]` instances | instance name | `heaters/control` |
| `extruder` | `[extruder]` instances | instance name | `extruders/control` |
| `output` | `[switch]` instances with an output pin | instance name | `outputs/control` |
| `input` | `[switch]` instances without an output pin, kill button, filament detector | instance name, `kill_button`, `filament_detector` | read through `inputs/state` |
| `tool` | laser, lathe, electronic leadscrew | `laser`, `lathe`, `els` | `tools/control` |
| `probe` | Z probe | `zprobe` | `probe/run` |
| `cycle` | drilling cycles | `drilling` | `cycles/run` |
| `rule` | `[temperature switch]` instances (board-owned local rules) | instance name | none |
| `voltage` | voltage monitors | monitor name | read through `voltage/state` |

Instance names become ids after lowercasing and mapping `-`, space and `.` to
`_`. A name that does not then match `[a-z][a-z0-9_]{0,31}`, two names mapping
to the same id within a family, an unknown module, or more than 64 resources
fail discovery: the board then reports diagnostics only and admits no control.
Nothing is renamed or dropped silently.

`parent` names a resource of a fixed parent family: a motor's parent is the
`axis` it drives (a slaved motor names its master's axis) or the `extruder` that
uses it. Discovery rejects a parent id that would be ambiguous between those
families. Endstops are `input` resources with their axis as parent. Assigned GPIO
uses `output` resources named in `[micro-ros] gpio` (`outputs.md`). Leveling
strategies are not listed as resources.

Discovery and this classification are tested natively; no list has been read
from a running board yet.

### Listing resources

`capabilities` returns up to eight descriptors per page. Start with
`generation` 0 and `cursor` 0, then repeat with the returned `generation`
and `next_cursor` while `more` is true. `family` filters (empty: all). A
`STALE_GENERATION` result means the registry changed: start again. Each
descriptor gives `id`, `family`, `parent`, `availability` READY,
`config_provenance` `config.ini` and `handle_generation`; the unit, frame,
limits and operation fields are left empty in interface v1 (the family
pages above and the per-family state topics carry those values).

## Lifecycle

`lifecycle` (SetLifecycle) needs the control lease, like any mutating
service. `DEACTIVATE` cancels every live ROS operation the same way
`operations/cancel` does, disarms the laser when one is configured, and
then refuses requests that add energy (motion, heating, outputs, tools,
jobs, G-code, configuration) with `DISABLED` until `ACTIVATE` or a new
lease. Requests that only remove energy (hold, stop, cancel, heater off,
motor disable) stay allowed. `ACTIVATE` is refused with `FAULTED` while
the machine is halted or faulted, and with `DISABLED` when `allow_control`
is off. A new lease always starts active. `state.session_state` shows
`CONNECTED_INACTIVE` and `machine_state` `INACTIVE` while deactivated.

## Message size limits

Sizes are the largest encoding the generated serializer produced for each
type with every bounded string and sequence filled to its limit.

| Transport | Budget | Rule |
|---|---|---|
| Best effort (state topics) | 1,000 bytes per sample | One sample must fit one 1,024-byte UDP packet |
| Reliable request | 1,920 bytes | Two input fragments of 960 bytes (largest request 1,426 bytes) |
| Reliable reply or reliable topic sample | 15,360 bytes | Sixteen output fragments of 960 bytes |

The largest reply is `capabilities` (resource list page, 13,633 bytes) and
the largest reliable topic sample is `diagnostics` (1,512 bytes). Four state
topics can exceed one packet when all eight entries are full:
`tools/state` (3,956 bytes), `motors/state` (1,650), `temperatures/state`
(1,331) and `inputs/state` (1,073). The contract requires the board to split
these into pages by encoded size, so a page may hold fewer than eight entries
(`motors/state` publishes 4 per page; the other paged topics are not published
yet, see [topics.md](topics.md)). Read `page_index`,
`page_count` and the snapshot generation to reassemble a complete set; a
missing page does not mean a resource disappeared. Every single entry fits one
page; the largest one-entry page is a tool state at 519 bytes.

To regenerate the manifest, pass `--codec-sizes` with the JSON-lines output of
the codec check (`tools/microros/integration/check_codec_profile.py`).

To regenerate complete source digests, pass `--external-roots` followed by a
JSON file mapping `sensor_msgs`, `diagnostic_msgs`, `std_msgs` and
`builtin_interfaces` to their package directories in the verified source
checkout. The first three are in the locked `common_interfaces` repository;
the fourth is in `rcl_interfaces`. A manifest generated without this mapping
reports external references as unresolved. Verify the source trees against the
lock before using them; supplying a path does not verify its origin.

The G-code operation status includes a bounded output tail and a truncation
flag; see [compatibility G-code](gcode-compatibility.md). A software stop
request is not a substitute for a physical emergency stop.
