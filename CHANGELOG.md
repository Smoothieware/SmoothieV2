# Changelog

## [Unreleased]

### Fixed
- SD card reads: a read into a buffer that does not start on a 32-byte cache line now goes through an aligned buffer. On a Prime this caused intermittent "error in config.ini" boots (the card failed to mount).
- micro-ROS firmware: 1,424 bytes less static RAM (+160 to +288 bytes heap): work buffers are shared and output, heater and input tables are sized to the configuration. Verified on a Prime board.
- micro-ROS: service requests were lost when several clients called the board at once. The firmware now has 5 request buffers (was 4; +2,112 bytes static RAM), and the Agent needs `microros/agent-patches/agent-replier-history.patch`. Verified on a Prime board for up to 3 concurrent clients; 4 or more can still lose requests (likely the board's buffer count; not traced).
- micro-ROS host: the `smoothie_actions` and `smoothie_trajectory` action servers hung on their first goal (service calls spun the server's own executor, and a running goal blocked cancel requests). Verified on a Prime board.
- Flash loader: programs with the data cache off (writes to flash bank 2 failed with it on in a diagnostic writer on the same board). It has flashed a Prime board through the console `flash` command.

### Changed
- The Prime micro-ROS build uses 12,288 fewer bytes of static RAM and 736 fewer bytes of optimized flash. Topic publishers share storage and read names directly from the catalog. New requests skip the history scan. See [firmware size](documentation/micro-ros/size.md) for both builds. Board behavior remains unverified.
- micro-ROS documentation: `testing.md` records the trigger of the intermittent "error in config.ini" boot failure (SD card mount, a data-cache line shared with a DMA buffer).
- micro-ROS firmware: the ROS task stack is 6 KB instead of 8 KB (about 2 KB more free heap; measured peak about 2.7 KB). Run on a Prime board under load: at least 3,412 B of the stack stayed unused.

### Added
- micro-ROS host package: `bridges.py` with a ROS parameter bridge over `config/get`, `config/set` and `config/save`, a joint-trajectory to `motion/move` converter with a segment runner and a `FollowJointTrajectory` action server (`smoothie_trajectory`), a `sensor_msgs/Temperature` converter and a URDF generator (no firmware cost).
- micro-ROS RAM gate: `check_ram_map.py --max-region axi|dtcm|sram_1=BYTES` caps each region and the result reports bytes per region; `--max-group lib_data|lib_bss|job_tables=BYTES` caps the middleware library and the job path tables.
- micro-ROS: the generated typesupport tables and type hashes are now `const` (about 12 KB less RAM in AXI) and the `capabilities` reply is paged by 4 resources (about 7.8 KB less DTCM); the job inventory table is built in place (3.1 KB less AXI). Measured in `documentation/micro-ros/size.md`.
- micro-ROS firmware: `motion/move` draws X-Y arcs and helixes (`arc_direction`, `arc_center_x`, `arc_center_y`; 0.01 mm chord error), reusing the existing move fences, hold and stop. Not run on a board.
- micro-ROS firmware: `motion/control` gains `SET_FEED_OVERRIDE` (`M220`, 10 to 200 percent) and `SET_POSITION` (`G92.4`, idle only, not marked homed); `motion/state` gains `feed_override_percent`. Not run on a board.
- micro-ROS firmware: `heaters/control` gains `SET_PID` (`M301` units, refused while tuning) and `temperatures/state` gains `kp`, `ki`, `kd`. Not run on a board.
- micro-ROS firmware: `motors/state` `fault_flags` now reports TMC2660/TMC2590 stall, over-temperature, short-to-ground and open-load bits from the driver's last readback. Not run on a board.
- micro-ROS firmware: seven restart-only config keys (axis max speeds, `max_speed`, default feed and seek rates, arc segment settings) on `config/get`, `config/set` and `config/save`.
- micro-ROS firmware: the job inventory is one in-place table with change detection by a 64-bit fingerprint, 3,104 bytes less AXI RAM (static estimate, to be measured).
- micro-ROS firmware: `config/get`, `config/set` and `config/save` accept a sixth key, `motion.z_axis_max_speed` (`[motion control] z_axis_max_speed`, mm/min, 1 to 60000), applied live with `M203 Z`. Not run on a board. The ROS work buffer grew from 3,328 to 3,584 bytes for the larger `inputs/state` rows.
- micro-ROS documentation: `security.md` gains DDS discovery port filtering notes.
- micro-ROS firmware: `motors/control` `SET_OPTIONS` accepts one boolean TMC chopper option per request (`random_off_time`, `double_edge`, `step_interpolation`, `cool_step`, `passive_fast_decay`), the same as `M911.3 S2` to `S6`. See `documentation/micro-ros/motors.md`.
- micro-ROS firmware: `inputs/state` now fills `event_count` for endstops (activations seen at the 10 Hz sample rate since boot; a shorter pulse is missed). See `documentation/micro-ros/probing.md`.
- micro-ROS size report (T18): `documentation/micro-ros/size.md` compares flash and RAM with mainstream at `-O2` and `-O0`. The large micro-ROS buffers (operation tracker, middleware arena, module, request/reply buffer) now live in SRAM_1 and DTCM, which leaves about 220 KB of heap in AXI SRAM instead of about 85 KB.
- micro-ROS state topics and remaining services (T16): `state` (machine, session and owner codes, 1 Hz and on change), `motion/state`, `joint_states` and `joint_quality` (SI units, 20 Hz), `operations/events` (one event per operation transition, gap-detectable) and `diagnostics` (configuration, safety, memory, lost events); `capabilities` lists the resource registry page by page; `lifecycle` DEACTIVATE cancels live ROS operations, disarms the laser and refuses energy-adding requests until ACTIVATE or a new lease. Every endpoint in the interface now has a handler or publisher. Test case inventory `tests/microros/cases.csv`, coverage check `tools/microros/reconcile_coverage.py` and `documentation/micro-ros/testing.md`. Not run on a board yet.
- micro-ROS host (T15): `ros2/smoothie_host` package with a read-only-by-default client (same-key retry on a lost response, `requests/get` lookup, BOOT_CHANGED/HISTORY_EXPIRED reported indeterminate and never replayed, lease renewal at a third of the duration without automatic re-acquire), action facade for the eight long operations with discriminator validation and two-step cancel, read-only CLI and Agent launch file; documentation `host.md`, `security.md` and `ros2-control.md` (unsupported in interface v1). Tested against a simulated board only.
- micro-ROS firmware (T14): opt-in `gcode/send` (needs `allow_gcode`) runs one allowlisted G-code line of at most 120 bytes on the command thread; its operation means "handled", not "motion finished", and keeps the last 256 bytes of console output (`output_tail`). With micro-ROS built in, over-long lines from the shell line-edit mode and from button-box actions are refused before the console queue.
- micro-ROS firmware (T13): `jobs/list`, `jobs/control` and `jobs/state` run G-code files from the SD card root through the firmware's own player; a job succeeds only once every line has executed. `config/get`, `config/set` and `config/save` read, change and persist five allowlisted planner settings with generation checks and an interrupted-save-safe write of `config.ini` (restored from `config.bak` at boot if power was lost mid-save). New `[micro-ros] allow_config` key.
- micro-ROS firmware (`MICROROS=1`): the `info`, `requests/get` and `control` services work. A ROS client can take, renew and release machine control (a lease of 250 to 2000 ms) and look up the outcome of any request it sent in the last 60 s; repeated requests with the same key run at most once. Every other service still answers `NOT_READY`; no request moves or changes the machine yet.
- micro-ROS firmware: while a ROS client holds control, console, telnet, websocket, Player, button-box and switch-input lines that could change the machine are refused with a busy message; status queries, `M112` and `M999` still work, and the new `ros takeover` shell command ends ROS control locally (`ros` alone shows the state).

- micro-ROS firmware: a safety task checks the ROS control lease every 10 ms, independently of the command thread. When a client loses control (lease runs out or `ros takeover`) while ROS-started work is running (possible once motion and heater services exist), the machine halts as with Ctrl-X and prints the reason; `M999` clears it, and the client must take control again.
- micro-ROS firmware: ROS clients can move the machine (`motion/move`, absolute machine positions in SI units), home axes (`motion/home`), hold, resume and stop motion (`motion/control`), cancel and look up operations (`operations/cancel`, `operations/get`) and clear a safety fault (`faults/control`). See `documentation/micro-ros/motion.md`. Not yet tested on a board.
- micro-ROS firmware: `motors/control` enables or disables a motor and sets its driver current (amperes, within the configured `max_current`) and microsteps (powers of two; steps/mm follows so positions stay in millimetres) on TMC2660 and TMC2590 boards. A slave motor follows its master; changes are refused while the machine moves. See `documentation/micro-ros/motors.md`. Not yet tested on a board.
- micro-ROS firmware: the board publishes `motors/state` at 10 Hz: enable command, current, microsteps, step position, driver type and parent axis for each motor, split into pages that fit one UDP packet (`documentation/micro-ros/topics.md`). Not yet run on a board; the other state topics are not published yet.
- micro-ROS firmware: `heaters/control` sets a heater target (taken literally: 1 and 2 are not presets, values outside `min_temp`..`max_temp` are refused, not clamped), turns a heater off, waits for a temperature band with a continuous dwell and a timeout, and runs a cancellable PID autotune that puts the previous gains back unless it completes. `temperatures/state` is published at 5 Hz. See `documentation/micro-ros/temperatures.md`. Not yet tested on a board.
- micro-ROS firmware: `probe/run` runs the configured probe along X, Y or Z with a timeout and cancel, and reports the travel to contact; `bed_level/run` CALIBRATE runs the probe strategy like `G32` (MEASURE and APPLY are refused as unsupported). Configured endstops are listed as input resources, and `inputs/state` publishes endstops and the probe at 10 Hz. See `documentation/micro-ros/probing.md`. Not yet tested on a board.
- micro-ROS firmware: `outputs/control` switches configured `[switch]` outputs (digital on/off, PWM power 0 to 1, OFF is zero output also on hardware PWM); outputs driven by a temperature switch stay owned by that rule and are refused. The `gpio` service reads and writes up to 8 digital output switches listed in the new `[micro-ros] gpio` setting (no raw pins). `outputs/state` (10 Hz) and `voltage/state` (5 Hz) are published, and `inputs/state` now also carries switch inputs, the kill button and the filament detector (with its encoder pulse count). See `documentation/micro-ros/outputs.md`. Not yet tested on a board.
- micro-ROS firmware: `extruders/control` sets an extruder's flow and filament diameter and runs firmware retract and recover as tracked, cancellable operations (refused on a cold hotend); `tools/control` selects an extruder (`T<n>`) and scales the laser power (no arm or manual fire); `cycles/run` drills one hole (`G81`/`G82`/`G83`) as a tracked, cancellable operation; `tools/state` reports extruders, laser power and lathe rpm. See `documentation/micro-ros/tools.md`.
- micro-ROS firmware: the `[micro-ros]` `allow_motion` and `allow_heaters` flags are now enforced; before, only `allow_control` was checked. Requests that only stop or switch off still pass. See `documentation/micro-ros/configuration.md`.

### Changed
- micro-ROS firmware uses less static RAM (figures in `documentation/micro-ros/size.md`): the micro-ROS library is built without ROS type descriptions, the firmware asks the micro-ROS typesupport for its handles directly (no introspection tables), the middleware pools match the 26 services and 13 topics with a two-fragment request history, `diagnostics` is bounded to four entries of four short values, ROS-task work buffers share one scratch area, and the operation tracker keeps the two latest lease renewals per client instead of 1,024. `requests/get` for an older renewal now answers `HISTORY_EXPIRED`. A link-map check (`tools/microros/check_ram_map.py`) fails the build if type metadata takes RAM again.

### Fixed
- micro-ROS firmware: the `switch <name> value` command reported a hardware-PWM switch as off whatever its value; it now reports the real state. ROS resources whose section names contain capitals, `-`, spaces or `.` are now found by the heater and output services (ids are normalized, the lookup used the raw name).
- micro-ROS firmware: a PWM switch now goes to its `halt_set_to` value on halt (mainstream leaves it at its off value).
- micro-ROS firmware: a suspended file job now blocks a ROS client from taking control.
- `M28` upload no longer opens a file whose name points into freed memory (micro-ROS builds only; the default firmware keeps mainstream behavior).

- Add an opt-in micro-ROS firmware build (`MICROROS=1 MICROROS_LIB=...`): in
  read-only or control mode the firmware starts one low-priority ROS task that
  waits for the network link, pings the micro-ROS Agent with backoff, opens one
  session over UDP and tears it down cleanly when the link or the Agent is
  lost. A flood of datagrams from other hosts no longer delays Agent traffic.
  Not yet verified on a board; the default firmware is unchanged.
- Add the micro-ROS startup logic: it reads the `[micro-ros]` section at startup,
  lists the configured machine (axes, motors, heaters, extruders, switches,
  tools, probe, rules, voltage monitors) as resources by family and id, derives
  a per-boot id from the hardware random generator, and prints the resulting
  ROS mode (`off`, `unavailable`, `diagnostics`, `read-only` or `control`).
  Discovery fails loudly on unknown modules, invalid or colliding names, or
  more than 64 resources. No ROS connection exists yet; the default firmware is
  unchanged.

- Add an opt-in micro-ROS build: `MICROROS=1 MICROROS_LIB=<dir>` links the
  prebuilt micro-ROS library only if its SHA-256 matches
  `microros/build-profile.json`. It is currently accepted only for the
  `microros_contracts` unit-test build; the default firmware is unchanged.

- Freeze ROS interface version 1: the endpoint manifest now records the
  measured maximum encoded size of every request, reply and topic sample and
  rejects any endpoint that exceeds its transport budget (1,000 bytes per
  best-effort sample, 3,840 per reliable request, 15,360 per reliable reply).
  Large state topics are paged by encoded size. Endpoints are not yet
  served by the firmware.

- Lock all firmware and micro-ROS dependency sources: the source lock now
  verifies the commit, tree and content of all 57 dependencies, the 16 local
  patches and the GCC 10.3 toolchain.

- Add an explicit service wait-set owner with finite requested poll timeouts,
  allocation before polling and checked cleanup quarantine. Request dispatch,
  firmware task integration and board timing remain unverified.

- Add schema-derived typed backing storage for all 26 ROS service requests and
  replies, including nested bounded sequences and string terminators. Storage
  cannot be copied. Native sanitizers and 832 Cortex-M7 codec round trips for
  all 52 request/reply types pass without global heap calls; executor lifetime
  integration and firmware RAM fit remain unverified.

- Add bounded ROS reconnect timing with capped exponential backoff,
  deterministic client-key jitter and reset after a stable 30-second connection.
  Socket cleanup remains a separate prerequisite; session wiring is pending.

- Add a candidate middleware service-cleanup correction: keep ordered cancel
  before deletion and wait for deletion status, avoiding a full timeout waiting
  for cancellation success status that the pinned Agent does not send.
  Clean rebuild and actual-library graph checks pass, including all 39 creation
  failure positions and complete ABI, codec, stream and allocation regressions.

- Add a preliminary fixed-capacity ROS entity owner generated from the declared
  endpoint inventory, with explicit partial creation and reverse cleanup.
  Actual ARM middleware creates and removes all 13 publishers and 26 services
  across five native DDS Agent connections with zero retained pool allocations.
  Fault injection verifies no-retry quarantine after actual service, publisher,
  node, clock, shutdown and context finalizers release their object then report
  failure. Executor/message storage, machine handlers and firmware integration
  remain unverified. A separate five-cycle graph check uses the production
  ROS-local steady-clock provider without synchronized UTC; kernel timing
  and packet transport remain emulated.

- Add a preliminary ROS context owner with explicit initialization stages,
  allocator lifetime, per-context transport options and reverse cleanup.
  Failed finalizers quarantine ownership. Actual ARM middleware passes 1,000
  node creation/teardown cycles with live-session liveliness probes against a native DDS Agent through a synthetic
  packet bridge, with zero retained pool allocations. Firmware task integration
  and board operation remain unverified.
- Add a candidate ROS initialization-options cleanup correction for reuse after
  finalization and failed initialization. Actual Cortex-M7 consumer checks pass
  finalized-object reuse, exhausted option capacity and retry after release;
  the clean rebuilt library passes ABI, codec, stream and allocator checks.
  Full session startup, teardown and reconnection remain unverified.
- Add a preliminary bounded ROS session memory pool with aligned allocation,
  coalescing reuse, safe resize/zero-allocation, overflow handling and accounting.
  Add an explicit rcutils allocator adapter and a candidate fix preserving the
  default allocator's context pointer. Actual rcutils consumer checks pass with
  native sanitizers and Cortex-M7 compilation. The rebuilt library passes a
  1,000-cycle generated-message allocation/release test on a Cortex-M7 emulator;
  session lifecycle and board memory qualification remain unverified.
- Record candidate native host-tool fingerprints and package versions, with
  checks for changed binaries, redirected launchers and package drift. This
  covers observed tools and libraries; full sysroot closure and build-route
  enforcement remain unverified.
- Add a read-only archived-source verifier that checks original bytes and Git
  modes against dependency tree identities without extracting files. It rejects
  changed archives, missing dependencies, duplicate or unsafe members and empty
  inventories; this does not qualify commit provenance or dependency closure.
- Add project-owned candidate micro-ROS compiler and colcon settings, with zero
  subscription slots. Add a metadata renderer that resolves only the reviewed
  ROS clock source, preserves the input snapshot and refuses conflicting paths
  or existing output files. These are build inputs; enabled firmware and final
  dependency closure remain unverified.
- Add a real Cortex-M7 codec pilot comparing generated size callbacks with
  serialized bytes and round trips. It exposed duplicate nested-sequence padding;
  the candidate generator correction passes the three-type library pilot.
  Both clean candidate archives pass 190 local types and 3,040 round trips,
  plus seven malformed-string cases. A separate regenerated-codec diagnostic
  covers 192 types including standard joint and diagnostic topics, repeated
  directly against the clean 1024-byte archive. Firmware integration remains
  unverified.
- Add an actual-client Cortex-M7 best-effort packet characterization: a
  1000-byte payload fits, the 1012-byte boundary fills a 1024-byte packet,
  and 1013 bytes is rejected without sending. This uses a transport sink;
  Agent traffic and board operation remain unverified.
- Add actual-client reliable-stream checks for the largest planned request and
  reply, reordered/duplicate request fragments, full output history and recovery
  after acknowledgement. These use synthetic peer traffic in a Cortex-M7
  emulator; live middleware, Agent and board acceptance remain unverified.
- Add an optional copied network-state snapshot for the future ROS task, with
  address-change generations and latched network abort/exhaustion handling.
- Add a preliminary session-owned UDP transport with asynchronous lifecycle,
  packet-size and sender checks, finite receive timeouts and explicit middleware
  ownership. Its callback adapter passes isolated checks against the pinned XRCE
  custom-transport implementation; firmware and ROS session integration remain open.
- Add an opt-in UDP bind start/poll and acknowledged close extension for the
  bundled network stack. Queue-full and delayed-close tests and processor
  compilation pass; ROS transport integration and board behavior remain open.
- Add an opt-in UDP receive-queue cap while preserving the legacy unlimited
  default. The real packet-admission path passes an isolated processor-emulation
  check for overflow rejection and recovery; live network load remains unverified.
- Add a preliminary, disabled-by-default micro-ROS configuration parser with
  duplicate and invalid-policy checks. Startup integration is not yet enabled.
- Document the preliminary policy settings and provide a disabled example
  section, with runtime and validation limits stated explicitly.
- Add a bounded resource-name catalog with copied pages, collision and parent
  validation, and stale-handle rejection. Machine adapters and startup wiring
  remain unimplemented.

### Fixed

- Clear a recovered service wait-set polling error when the next poll is idle.

- Reject configured ROS domains above 232 consistently with context admission
  and the DDS UDP port range. Configuration and context share one limit.

- Match the preliminary UDP adapter to the candidate 1024-byte XRCE library
  profile, preserving whole-datagram checks and one-byte overflow detection.
  Isolated transport and real-client callback checks pass; runtime integration
  and actual stream capacity remain unverified.
- Add candidate generator corrections for bounded string-sequence maximum sizes,
  element storage limits and malformed received strings. Seven targeted cases
  and valid package round trips pass in the diagnostic link.
- Reject numeric micro-ROS settings containing control whitespace before a sign
  or an embedded zero byte and trailing data.
- Enforce the micro-ROS contract's maximum two-second lease in startup policy
  parsing, including disabled configurations.
- Restore scheduler operation and report out-of-memory when the heap-extension
  failure hook returns.
- Forward the caller context correctly in wrapped reentrant allocation and
  report heap-extension failure to the requesting Newlib context.
- Reject heap adjustments that cross its lower or upper boundary, including
  extreme negative and positive requests.
- Reject duplicate module instances and keep a rejected registration from
  removing or crashing on the original module's registry entry.
- Verify the actual compiler archive and installation against their recorded
  digests when checking source inputs for a qualified build.

### Changed

- Document the existing FreeRTOS heap allocation and unavailable low-water mark.

- Add an opt-in compiler path mapping for reproducible firmware builds.

- Record console switch, GPIO and configuration mutation paths that need
  source-aware admission before ROS control can be enabled.

- Record the legacy console queue's copy and output-stream ownership constraints
  for the future ROS command handoff.

- Inventory the existing machine configuration samples as candidate fixtures;
  their hardware behavior remains unverified.

- Distinguish the optional firmware DFU loader from the board's separate ROM
  boot recovery route in the source inventory.

- Reject stale module-family entries that no longer exist in the firmware
  source tree when validating the micro-ROS source inventory.

- Exclude unfinished micro-ROS module sources from normal firmware builds and
  reject attempts to enable the unqualified integration.

- Clarify that the diagnostic vendor manifest does not prove which packages
  were built or establish the final dependency and license closure.

- Check diagnostic middleware service and publisher slot counts against the
  endpoint registry; firmware activation and queue capacity remain unverified.

- Record candidate ARM tool executable hashes for source qualification; the
  toolchain and integrated firmware remain unqualified.

- Require the selected compiler executable to match its locked digest before
  the source validator can accept a qualified build.

- Verify a second clean diagnostic build of the candidate clock and middleware
  library; firmware integration and board behavior remain unverified.

- Reject missing, duplicate or incomplete module-family entries in the
  source-lock inventory validator.

- Record boot-owned FET controls, dummy temperature sensor fallback and motor
  driver setting limitations in the micro-ROS source inventory; ROS support
  remains unimplemented.

- Update the source decisions to reflect candidate patch-chain verification and
  the diagnostic library rebuild; final qualification remains open.

- Record a reproducibility comparison for the draft interface library; firmware
  integration and board behavior remain unverified.

- Require immutable source identities and a clean matching board checkout for
  both Prime variants before the micro-ROS source lock can qualify.

### Added

- Record candidate endpoint and host-action schema digests including reachable
  standard ROS definitions; compatibility and runtime behavior remain unverified.

- Prepare a candidate middleware receive-buffer bounds fix with targeted
  oversized-payload checks; full integration and board verification remain open.

- Prepare a candidate middleware fix for incoming-message expiry across time
  synchronization; full integration and board verification remain open.

- Add a preliminary ROS-local monotonic clock adapter and optional rcutils
  source-selection patch; synchronized UTC and firmware integration remain open.

- Prepare a capacity-limited string scan in the candidate C generator fixes;
  the generated library remains unqualified.

- Prepare a candidate generated bounded-sequence validation fix; other
  collection types and full-schema qualification remain open.

- Prepare a candidate generated-code fix for propagating codec failures;
  deserialization and full-schema qualification remain open.

- Prepare a candidate generated bounded-string validation fix; nested and
  malformed input handling still require qualification.

- Prepare a candidate generator fix for bounded nested message collections;
  wire-size and full-schema qualification remain open.

- Add a candidate bounded-string size fix for the C type-support generator and
  a generated-code regression check; broader serialization remains unverified.

- Verify locked source patches in isolated scratch against their base and result
  digests; the candidate error-string patch is not yet qualified.

- Prepare a candidate rcutils patch and regression check for a non-terminated
  no-error string in its low-allocation configuration; integration remains open.
- Check edited fork source against its own digest while independently requiring
  the pinned upstream baseline; the complete source lock remains unqualified.
- Add preliminary arithmetic for converting a FreeRTOS tick and overflow
  snapshot to monotonic milliseconds; it is not connected to FreeRTOS or ROS.
- Add a task-context FreeRTOS clock snapshot adapter; ROS integration and
  physical timing behavior remain unverified.
- Record candidate libyaml and Uncrustify source identities for conditional host
  dependencies; actual selection and patch qualification remain open.
- Record the existing timer-driven step generation boundary for integration.
- Record the configured kinematics boundary for ROS motion integration.
- Record the existing motion planner boundary for ROS commands.
- Generate the full draft interface package and link two representative type
  supports in a diagnostic stub; firmware and runtime behavior remain unverified.
- Check that two generated type supports link into an isolated Prime firmware
  diagnostic image; the ROS node, endpoints and hardware remain unverified.
- Identify the missing clock dependency in a diagnostic ROS-node firmware link;
  a real clock and node integration remain unimplemented.
- Document the provisional ROS interface and the limits of its manifest.
- Record successful generation of an early ten-message interface snapshot;
  the complete interfaces and firmware integration remain unverified.
- Add a preliminary per-member Arm archive attribute check; integrated-link and
  runtime compatibility remain unverified.
- Document flashloader FatFs and candidate developer-tool notices as part of
  the ongoing license review.
- Begin draft bounded ROS common schemas for commands, receipts, results,
  status codes, settings, timestamps and axis targets, with preliminary package metadata;
  these are not generated or connected to firmware.
- Draft bounded movement, lease-control, request-lookup, resource-discovery
  and device-info service schemas; none of these endpoints is implemented.
- Draft cancellation, lifecycle, fault and motion-control service schemas;
  ROS safety and control integration remain unimplemented.
- Draft operation-status lookup and gap-detectable event schemas, including a
  bounded G-code output tail; operation tracking and publishing remain unimplemented.
- Draft machine and motion snapshot schemas with position provenance; no ROS
  snapshot producer or publisher is implemented.
- Draft paged motor, temperature, input, output, tool and voltage state
  schemas, including named input roles; these do not yet read or control hardware.
- Draft job-state and host action schemas; job progress and action handling
  are not yet implemented.
- Draft typed service schemas for configured machine feature families;
  adapters, validation, safety and physical support remain unimplemented.
- Draft read-only settings and job-listing schemas; neither endpoint is implemented.
- Add an initial message, service and action schema check for unbounded fields
  and missing local types; generation and size validation remain required.
- Add an initial endpoint manifest generator that marks unmeasured payload
  limits and the resulting manifest as unqualified, and checks the declared
  communication profiles against the draft contract. Its local schema closure
  hashes do not yet cover external ROS message definitions.
- Begin the micro-ROS integration with an offline source-identity validator and
  an initial inventory of Smoothieware source families. Machine interfaces and
  hardware support are not implemented yet.
- Record candidate build dependency identities, including conditional Agent
  GoogleTest and memory sources, and the remaining qualification limits.
- Add a provisional repository manifest with exact candidate source commits.
- Record the existing registered-module factories in the source inventory.
- Classify the display font data and network download helper in the source
  inventory while retaining legacy behavior as a regression requirement.
- Record identified third-party license notices in the bundled firmware.
- Record command-thread and configuration persistence boundaries in the
  source inventory.
- Record motion-queue, motor and analog reference limitations found during
  source inspection.
- Record ADC, thermistor and PWM source behavior relevant to sensor validity
  and safe output control.
- Record the existing firmware update entry points and recovery evidence limit.
- Record that some hardware pin-allocation conflicts are only reported by
  existing callers, for the ROS GPIO ownership review.
- Record the candidate atomic-library selection that still needs target-link
  verification.
- Record matching baseline binaries from separately captured source archives.
- Record the module registry's unverified duplicate-instance handling for
  the ROS resource-discovery implementation.
- Record selected candidate compiler binary identities from the remote worker.
- Record the limits and unresolved clock and input-history constraints of the
  larger diagnostic micro-ROS client build.
- Verify the candidate Arm compiler archive checksum and selected binary
  components against the remote worker.
- Verify all files and links of the installed candidate compiler against the
  matching official archive.
- Record the candidate compiler archive's source in the source lock.
- Record the candidate 64-bit atomic fallback's preemption risk for the
  integration audit.
- Verify the diagnostic micro-ROS source archive against the corresponding
  candidate dependency content digests.
- Clarify the diagnostic build's network isolation and remaining host inputs.
- Record the existing configuration parser's duplicate-key behavior for the
  ROS policy validation design.
- Record the candidate Agent and client protocol-version comparison without
  claiming runtime interoperability.
- Record the additional bundled network-source license notice.
- Record the candidate micro-ROS error-state threading constraint.

### Fixed

- Reject string-length bounds on non-string draft interface fields.
- Reject circular local message dependencies when preparing the draft endpoint
  manifest; generated types and firmware integration remain unverified.
- Report malformed interface sequence bounds as validation errors.
- Reject source-tree symlinks that resolve outside the hashed tree or into
  excluded Git metadata, where inputs could change without changing the lock.
- Detect missing, unpinned or modified DFU packaging source in the firmware
  source-lock validator.
- Require explicit dependency patch inventories and reject declared patches
  until the source-lock checker can verify their identities and application.
- Require nonempty firmware and dependency source origins in the candidate
  source-lock checker.
- Check the firmware license file against its recorded content digest.

## Earlier upstream changes

The upstream repository did not contain a changelog. Its Git history remains
the authoritative record; the following recent changes are included for context.

- 2026-10-22: Improve detection of leading `~` or `!` in console input.
- 2026-10-22: Add axis backlash compensation.
- 2026-08-17: Add instant pause or feed hold.
- 2026-08-11: Add lathe support.
