# Source and integration decisions

Status: source investigation in progress. There is no working micro-ROS
integration in this checkout yet.

- The upstream baseline is `https://github.com/Smoothieware/SmoothieV2.git`,
  commit `e9eef522aa4bae253027f2ac36e247e20b4e362c`, Git tree
  `567b3e5d656fac2a7683c4a1978e1b67441a99e5`.
- Bundled firmware includes distinct third-party notices: the STM32 HAL's
  `Firmware/Hal/STM32H7xx_HAL_Driver/License.md` identifies BSD 3-Clause,
  CMSIS headers under that tree identify Apache 2.0,
  `Firmware/Hal/usb/USBDevice/LICENSE` contains Apache 2.0, and
  `Firmware/Hal/network/src/LICENSE-MIT` contains an MIT notice. These paths
  are covered by the firmware tree digest; this is not an exhaustive license
  inventory or a distribution compatibility determination.
- The flashloader has additional FatFs notices: `flashloader/FatFs/st_license.txt`
  identifies ST's BSD 3-Clause terms, while the header of
  `flashloader/FatFs/src/ff.c` contains ChaN's separate redistribution terms.
  Both files are covered by the flashloader tree digest. Their presence is not
  a completed third-party notice or distribution review.
- The candidate `ament/uncrustify_vendor` package declares its wrapper Apache
  2.0 and identifies Uncrustify as GPL v2 in its package manifest. Whether
  this developer tool is selected, shipped or relevant to a final build remains
  unverified; a source inventory alone does not determine distribution duties.
- The firmware continues to use the M7 core, its existing FreeRTOS and
  FreeRTOS+TCP. The M4 remains asleep. No alternate network or scheduler has
  been integrated.
- In the pinned `Firmware/src/Module.cpp`, inserting an instance into an
  existing module group ignores the map insertion result and returns success.
  The fork now checks insertion results and protects original registry entries
  when rejected objects are destroyed. Focused native fixtures reproduce and
  cover the collisions; actual duplicate machine configuration on a board
  remains unverified. Factories and startup admission still need integration.
- The preliminary resource catalog copies at most 64 IDs, family names and
  parent names, and provides generation-checked pages of eight. It does not
  enumerate the machine or implement ROS capabilities yet. Owning adapters
  will supply typed bindings, capability metadata and authoritative limits;
  the catalog stores no module pointers or generated ROS objects.
- The read-only board source repository is Smoothieware/Smoothieboard2 at
  commit `7dc4f9a972ad3e3587952171e63b278ee9997f10`. The clean tracked
  `V2_P11_Prime2660` and `V2_P12_Prime2590` trees have Git identities
  `3dfec8fc0394c51a3f96feb4f01cfb9e2400157b` and
  `9e11072fab29666f46c1a5e237fe66fd0ef7d89c`, respectively. These are
  schematic sources, not identification or qualification of a physical board.
- ROS 2 Jazzy is a candidate, not yet a qualified firmware dependency. The
  candidate source list records revisions verified against existing clean
  checkouts and the license/notice paths found there; it is not a complete
  source lock or a license compatibility determination.
  `microros/candidate.repos` is a provisional 57-repository export of those
  recorded URLs, paths and commits. It must be regenerated and reconciled with
  the lock whenever the candidate list changes; it does not describe build
  selection, patches, submodule initialization or a complete dependency graph.
  Raw package license declarations are preserved separately from license-file
  paths. The candidate development-tool inventory includes an Uncrustify
  vendor package declaring GPL version 2. The historical diagnostic build
  explicitly ignored that vendor package, while building a separate
  `ament_uncrustify` wrapper; neither fact determines the final build's
  dependencies or distribution obligations, which remain to be reviewed.
  Ten candidate checkouts have no ROS package-license declaration in the
  inventory. Their recorded license paths still exist: Micro-CDR, both XRCE
  Client checkouts, XRCE Agent and the Fast-CDR gitlink contain Apache 2.0
  license texts; spdlog contains an MIT license text; Asio contains Boost
  Software License 1.0. The foonathan/memory, tinyxml2 and Android-ifaddrs
  checkouts have copyright/license notices in the paths listed in the lock.
  This is a source inventory, not a determination of the obligations for a
  particular binary or distribution; transitive notices and linked sources
  still need review.
  The diagnostic source archive matched its pinned SHA-256; its 36 manifest
  entries matched corresponding candidate-lock origins, commits and source
  content digests before workspace transformations (remote job
  `c5b3393010d74bfb870576b056946abe`). This verifies those archived inputs,
  not the final transitive dependency closure or the transformed workspace.
  The diagnostic build ran in a network-unshared namespace and installed its
  Python packages from its verified local wheelhouse. It still had access to
  the worker's filesystem and installed system tools and libraries, so an
  offline build is not proof of a hermetic or fully pinned environment.
  The source validator requires `--compiler PATH`, `--toolchain-archive PATH`
  and `--toolchain-root PATH`. It checks the archive and compiler hashes, the
  installation tree digest and that the compiler is inside that tree. The
  tree digest covers file contents, paths, executable bits and symbolic links;
  it excludes empty directories and other permission bits. The candidate GCC 10
  installation was also compared against its archive, including file modes.
  The eventual build route must enforce these checks; host system libraries
  and complete build closure remain unverified. The source lock remains a
  candidate and does not authorize enabling micro-ROS.
  GNU Arm Embedded 10.3-2021.10 is selected for integration work because it
  matches the upstream recommendation and has built the firmware and diagnostic
  client library. The lock remains unqualified; runtime and board compatibility
  still require verification.
  The diagnostic build finished 61 host-tool packages and 77 MCU packages.
  All 61 host-tool names map to candidate package manifests; 75 MCU names map
  to manifests and the remaining two are the Micro-CDR and XRCE Client CMake
  projects described below. The candidate workspace contains two `rcl`
  source trees with overlapping package names. The diagnostic script ignores
  `ros2/rcl` and compiler diagnostics identify `uros/rcl` as the source used
  for `rcl`. It also copies or moves selected packages and adds other ignore
  markers. These selections and transformations must be explicit, pinned and
  independently checked in the final build; package-name matches alone do not
  establish dependency closure.
  A preliminary comparison of the 77 package names in the diagnostic client
  build against candidate ROS package manifests found 14 dependency names
  without a matching ROS package manifest in the candidate MCU/tool sources.
  This list includes system dependencies, non-ROS CMake packages and entries
  that may be disabled by the build profile; it is not proof of 14 missing
  libraries. Resolve each against the final build's actual configuration and
  pinned host tools before claiming closure: `yaml`, `python3-empy`,
  `libatomic`, `rmw_connextdds`, `rmw_cyclonedds_cpp`, `rmw_fastrtps_cpp`,
  `rmw_fastrtps_dynamic_cpp`, `microcdr`, `microxrcedds_client`,
  `rosidl_generator_py`, `rosidl_typesupport_fastrtps_c`,
  `rosidl_typesupport_fastrtps_cpp`, `liblttng-ust-dev` and `pkg-config`.
  In the candidate `rcl` source, YAML is conditional on non-micro-ROS mode,
  which defaults off for that dependency path; the diagnostic build's generated
  tracing configuration disables tracepoints, which bypasses its LTTng and
  pkg-config search. Confirm the effective settings again in the final build.
  Three names in that preliminary list have identifiable candidate inputs:
  the `microcdr` and `microxrcedds_client` CMake projects are in the pinned
  Micro-CDR and Micro-XRCE-DDS-Client repositories, respectively; the
  diagnostic wheelhouse and requirements lock include EmPy 3.3.4, the Python
  package corresponding to `python3-empy`; the diagnostic environment's
  package inventory confirms that archive was installed. This does not prove
  that the final build uses those exact inputs or that the other names are
  unnecessary.
  Candidate `rcutils` declares `libatomic` in its package metadata, checks
  for `__atomic_load_8` in that library and links it when the check succeeds;
  it also offers a separate `RCUTILS_NO_64_ATOMIC` implementation option.
  The effective target configuration and any required library must be proven
  in the final link rather than inferred from the package declaration.
  The larger diagnostic profile enables that fallback: its
  `rcutils/src/atomic_64bits.c` implementation uses hashed spin locks. A
  higher-priority task or interrupt spinning on a lock held by preempted code
  could deadlock; actual call contexts and a safe target implementation remain
  to be established and tested. The clock-library diagnostic link map includes
  client, clock and timer code as well as the atomic load, store and exchange
  helpers. This is a stub link, not proof of final firmware call contexts. The
  FreeRTOS critical-section mask does not cover interrupts more urgent than
  its configured syscall threshold; any solution must account for those
  interrupts and prove which contexts can invoke ROS APIs.
  The same profile enables `RCUTILS_NO_THREAD_SUPPORT`, which removes the
  thread-local qualifier from the error state in `rcutils/src/error_handling.c`.
  All affected call contexts need single-task ownership or a separately
  verified thread-safe configuration before concurrent integration.
  The same diagnostic configuration exposes a one-byte unterminated unset-error
  string in the pinned rcutils source. A candidate patch has passed native
  checks for both low-allocation and normal configurations and compiled for
  Cortex-M7 and was included in a diagnostic library rebuild; it has not been
  qualified in the final build or tested on a board.
- The source validator checks the firmware checkout's commit and committed tree
  plus content digests of the license, `Firmware` and `flashloader` trees, and
  `tools/dfu.py`, which the optional DFU packaging target invokes. It
  rejects source-tree symlinks that resolve outside the hashed tree or into
  excluded Git metadata. With `--board-root`, it also checks the board
  repository's commit, the two tracked Prime tree identities and tracked or
  non-ignored untracked changes in those directories. Git-ignored files are
  outside that check. A lock marked complete requires that checkout check;
  the actual board checkout also passed the board-specific check remotely. It
  requires an explicit dependency patch inventory. With an isolated
  `--patch-work-root`, it verifies the original dependency tree, patch hashes
  and the resulting tree after each patch. Candidate patches and the candidate
  lock cannot authorize a qualified build. The checker does not yet verify
  every build input or prove the complete transitive dependency closure. Keep
  the lock in candidate state until those gaps and the toolchain are resolved.
- The candidate micro-ROS Agent's superbuild names Micro XRCE-DDS Agent
  `v2.4.3`. That tag resolved to commit
  `73622810d984349b80bbac0ef55fc0b694d62222` and tree
  `30de05fce045d2cc40c3b911f4dc5085b24f1ab4`; the checkout was inspected.
  Candidate Fast DDS and Fast CDR source identities are recorded, but the
  complete host dependency graph and compatibility still need qualification.
  The Agent package's direct `find_package` names were mapped to candidate
  ROS manifests, except `microxrcedds_agent`, which is the separately recorded
  XRCE Agent CMake project. Mapping a name to a source is not proof that its
  transitive dependencies or required versions build together.
  Its optional logger superbuild names spdlog `v1.9.2`; the candidate source
  inventory records that tag's resolved commit and content digest. The actual
  Agent profile and any system-supplied alternative remain unqualified.
  The XRCE Agent's default peer-to-peer build asks for client version 2.4.3;
  the candidate embedded client identifies itself as 2.4.2. Version difference
  alone does not establish a protocol incompatibility; end-to-end
  interoperability and the host's own client dependency still require proof.
  Their pinned XRCE type headers both declare protocol version 1.0, and the
  Agent's `Root.cpp` checks the major version during client creation. Matching
  constants do not verify serialization, entity creation or fragmented traffic.
  The Agent source defaults its reliable-stream depth to 16, while the plan's
  initial MCU profile requests 64 history slots. These settings are defined at
  opposite ends and may have different semantics; test large fragmented reliable
  traffic in both directions rather than assuming either compatibility or a
  defect from the different values.
  The candidate Fast DDS checkout has uninitialized third-party submodules;
  their gitlinks are not equivalent to a complete checked-out source closure.
  The locally available image
  `microros/micro-ros-agent@sha256:76b7a4382ea1d34f65027449c518335dea5641154bcaa62bfe84b1691eb33c53`
  was inspected offline in a read-only container. Its 400 installed package
  versions are in `agent-image-packages.tsv` (SHA-256
  `d6a34a8fd29e1c3898eda4438aa26e4f18e9f8ca53fdacb966186f04655141b9`).
  The installed Agent executable has SHA-256
  `57360781ed9ec4475f0ca19e1e28c73cccaab292d16ede2d4670acfc0324015a`;
  no Git directories were present under the image's `/uros_ws` through depth
  four. The image is a possible runtime candidate, not proof that it was
  built from the candidate source revisions.
- Two independently dispatched diagnostic builds of the complete draft interface
  package produced byte-identical libraries and 2,596 headers. Their common
  library SHA-256 is `2bfa3b1fc163330bf4b18735c9dde2c8d7ad2eb50d1326ffe351b4ebd375b049`.
  The selected diagnostic configuration, source closure, integration and board
  behavior are not yet qualified.
- The diagnostic artifact called `built_packages` is a list of vendored
  repository identities, not a record of packages actually built. The pilot
  marks `libyaml_vendor` and `uncrustify_vendor` ignored for colcon even though
  their repositories appear in that file. The colcon discovery lists and build
  logs need reconciliation with linked system dependencies and licenses before
  the dependency closure can be qualified.
- The whole-job ARM dispatcher has reported Arm GNU 12.3.1, Ruby 3.3.8 and
  Rake 13.3.1. A diagnostic mainstream Prime build linked firmware and
  flashloader binaries with this compiler, with warnings. Its dispatched
  snapshot omitted Git metadata used for the version string. A follow-up
  build supplied checkout metadata, verified the commit/tree and source
  digests, and a remote binary readback found the expected version string.
  Two separate jobs using the same source archive and controlled build time
  produced identical firmware and flashloader binaries. Their original ELF
  files differed, but each pair matched after debug information was stripped.
  A separately captured archive of the same checkout also passed source
  identity checks and produced matching firmware and flashloader binary hashes
  (dispatcher job `22498d3890ed41ff98e5424bd5580406`). Unstripped ELF
  reproducibility, a hermetic toolchain lock, feature-disabled parity and full
  micro-ROS ABI compatibility remain unverified.
  A remote readback of selected installed tool binaries (job
  `8d2b324aef064b51843ed3712e4069ad`) recorded SHA-256 values:
  `gcc` `99a713621ce2b7c645e0847b42cc07dfb4f9b03f18048e8a1cfd3d660b5b0c38`,
  `g++` `080d80e0de77f1a1745f90b9f38a1b678fed735e1e3c2acf141ce18f5911f8c3`,
  `as` `d747fa0824bafd5eaa53937422f281b46ae635aecaf921f80e74de645bf4f659`,
  `ld` `11782c84465eb277f446aaa5b0b2135d976f9c96352b5ac40d90b05aee9c315b`,
  `cc1` `ef67de9d870d0bc1054ac930ccca50061b0bc83222e1c3812a24526723d9d575`
  and `cc1plus` `003f2ff17cf1a12db44b9c142269a46add7662462044aef4fbb8d8e797826d2b`.
  Arm's published SHA-256 for the Linux x86-64 bare-metal archive is
  `12a2815644318ebcceaf84beabb665d0924b6e79e21048452c5331a56332b309`;
  a downloaded archive matched it, and the five regular-file components
  `gcc`, `g++`, `as`, `cc1` and `cc1plus` matched the worker hashes (job
  `d05cc72816b34b91b6d20274979f66f7`). A subsequent complete archive-to-worker
  comparison verified content for 6,350 regular files and the presence of 46
  hard links and 414 directories, including the linker and libraries, with no
  missing, content-mismatched or extra entries (job
  `af1153bf38014c46909661f1e1e4b78e`). File modes were not compared. The source is
  [Arm's 12.3 release archive](https://armkeil.blob.core.windows.net/developer/Files/downloads/gnu/12.3.rel1/binrel/arm-gnu-toolchain-12.3.rel1-x86_64-arm-none-eabi.tar.xz)
  and its [published checksum](https://armkeil.blob.core.windows.net/developer/Files/downloads/gnu/12.3.rel1/binrel/arm-gnu-toolchain-12.3.rel1-x86_64-arm-none-eabi.tar.xz.sha256asc).
  This identifies the installed toolchain at the time of the check; it does
  not pin the other build-environment inputs or by itself qualify GCC 12.
  Upstream names GCC 10.3.1 as its supported compiler, so the common compiler
  decision is deliberately not closed.
- A separate dispatcher readback of the build host reported Python package
  `3.14.3-0ubuntu2`, `pkgconf` `2.5.1-4`, `bubblewrap` `0.11.1-1ubuntu0.3`
  and `libc6` `2.43-2ubuntu2.7`. These are observations of that host, not a
  hermetic toolchain lock or proof that every listed package was used.
- Historical standalone build logs show matching Cortex-M7 hard-float and
  FPv5-D16 flags in sampled client objects, but also globally define
  `__attribute__(x)` away and use a different optimization profile. They do
  not establish ABI or semantic compatibility with this firmware. The new
  integration must audit the flags, verify generated configuration and inspect
  all archive members before use. A remote diagnostic client build using the
  historical source bundle and profile succeeded with the attribute-suppression
  macro removed; it also linked a standalone test application. Sampled compile
  lines confirm the macro was absent. This does not prove compatibility with
  Smoothieware or with the final interface profile. The historical
  profile permits zero services and two publishers, below this plan's
  requirements, and cannot be reused unchanged.
- A remote `readelf` comparison of that diagnostic client archive and the
  mainstream firmware found the same v7E-M CPU architecture, FPv5-D16 FPU,
  VFP-register calling convention and small-enum attribute in all 2,037
  archive members and the firmware ELF. This limited attribute comparison is
  not an integrated firmware link, full ABI audit or hardware validation.
- A larger diagnostic micro-ROS client archive and stub linked successfully
  on the remote worker (job `80bd7e4a336549cb8dc693760c9e57e7`). Its generated
  configuration sets 16 publishers, 32 services, two subscriptions, two shared
  middleware history slots, 64-fragment input and output streams and a 512-byte
  custom transport MTU. Sampled compile commands use `-O2` and still define
  `CLOCK_MONOTONIC=0`. The stub does not create the service set, and no runtime
  concurrency, real monotonic clock, Agent interoperability, integrated firmware
  or board behavior is established. The final profile must resolve and test
  the shared input pool and clock before being used for machine control.
- A later remote pilot generated headers and library objects for ten early
  draft common messages. Its separate stub application used standard message
  types and did not exercise those generated messages. The full current package,
  service generation, serialization, integrated firmware and hardware remain
  unverified; the diagnostic clock and allocation caveats still apply.
- Firmware builds may opt into stable source paths with
  `SMOOTHIE_NORMALIZE_SOURCE_PATH=1`. A compiler-level test checks that the
  option removes the local firmware directory from an ARM object. Two debug
  builds in one remote job produced identical firmware and flashloader images
  from differently named directories. Cross-job reproducibility and hardware
  behavior remain unverified.
- `source-inventory.csv` enumerates source families for subsequent review;
  its `UNIMPLEMENTED` entries do not assert that the underlying legacy
  Smoothieware functionality is absent.
- The diagnostic mainstream image has not been flashed or verified on hardware.
- The preliminary UDP transport retains a socket until its asynchronous close
  is acknowledged, caps its receive queue at four packets and receives through
  1025 bytes of owned storage to detect truncation above the 1024-byte MTU. It
  rejects foreign senders, partial writes and stale network contexts. Native
  boundary tests and compilation against the real processor headers pass;
  a separate processor-emulation check exercises the real receive admission
  and FreeRTOS list operations. The callback adapter also passes isolated checks
  against the pinned XRCE custom-transport code, including preventing a probe
  from taking or closing the live transport. These checks do not establish live
  Ethernet, ROS session and startup integration or board operation.
- Candidate generator corrections pass processor-emulation checks directly
  against clean archives: 190 local types / 3,040 minimum/maximum-content round
  trips and seven bounded-string-sequence validation cases for each profile.
  The 1024-byte candidate also passes 192 types / 3,072 round trips including
  standard joint and diagnostic messages under a finite synthetic profile.
- Actual-client stream checks support a conservative 1000-byte best-effort
  payload budget. With input history two (four before the 2026-11-20 RAM
  reduction) and output history sixteen,
  a 1449-byte request survives reordered/duplicate fragments and a 13633-byte
  reply fits in fourteen packets. Full output history rejects another large
  reply until acknowledgement restores capacity. These constructed-peer checks
  do not qualify live RMW/Agent behavior, production allocation or board memory.
- A preliminary session memory pool uses caller-owned aligned storage and
  bounded metadata, preserves data when resizing, coalesces freed regions and
  reports exhaustion without using the global heap. Native address/undefined
  behavior sanitizer checks and Cortex-M7 compilation pass. An explicit rcutils
  adapter passes the pinned consumer's allocation, zeroing, failed-resize,
  free-on-failure and exhaustion/recovery checks. Its copied allocator borrows
  the pool for the entire middleware lifetime. The pinned upstream default
  setter discards `state`; a candidate patch preserves it, with a failing
  consumer check before the correction and a passing check afterward.
  `tools/microros/integration/check_allocator.py` runs that check on ni-vm with
  the original pinned allocator source and generated headers. Rebuilding the
  complete library with this patch passes. Its generated discovery response
  initializes, assigns string storage and finalizes 1,000 times in a Cortex-M7
  emulator with zero retained allocations, stable high-water usage and global
  heap fallback forbidden. This synthetic test does not establish session
  reconnect or the complete endpoint memory budget. Quiescent default
  installation/restoration, lifecycle ownership and hardware operation remain
  unverified; this pool is not connected to the firmware runtime.
- No micro-ROS firmware image has been built; the lock, interface definitions
  and all runtime endpoints remain to be completed.
- The pinned rcl initialization-options code retains its freed implementation
  pointer after finalization and failed initialization. A candidate patch clears
  both pointers. Its actual-library Cortex-M7 test fails before the patch and
  passes finalized-object copying, option-slot exhaustion and retry afterward.
  The clean rebuilt library passes codec, stream and allocator checks. Firmware
  session integration and endpoint teardown remain unverified.

- A preliminary context owner explicitly owns initialization options, context,
  steady clock and node. An actual-library Cortex-M7 emulator passes repeated
  transport failures and allocation pressure, plus 1,000 successful node
  creation/teardown cycles against a native Agent using DDS. Live-session
  liveliness probes preserve the transport: exactly 1,000 opens and closes. Configured node
  identity and domain are read back; each cycle returns all pool allocations
  with stable high-water usage and no global heap fallback. The emulator uses
  a synthetic packet bridge. This does not qualify FreeRTOS sockets, Ethernet,
  endpoint behavior or board operation.

- A preliminary entity owner creates the declared publisher/service graph from
  typed metadata and retains ownership through reverse cleanup. It has no
  executor, request storage or machine callbacks yet. Graph creation alone
  does not implement the hardware endpoints; firmware integration is unfinished.

- Actual-library fault injection verifies quarantine when service, publisher,
  node, clock, shutdown or context finalizers report failure after releasing
  their object: repeated cleanup and restart do not reuse uncertain ownership.
  Tests end the isolated process with retained storage alive. This verifies
  quarantine, not recovery or every upstream partial-release failure path.

- The candidate service-cleanup patch keeps cancel-before-DELETE ordering and
  waits for DELETE status. The pinned Agent sends READ_DATA status only on
  error, so waiting for a successful cancel status adds a timeout per service.
  The old actual-library guard fails; the clean rebuilt library passes five
  complete graphs, all 39 creation-failure positions and subsequent full retry,
  plus ABI, codec, stream and allocator checks. Observed emulator graph cycles
  were 5–8.5 seconds after the change and 37–41 seconds before it; these are
  observations under shared build-host load, not hardware timing guarantees.

- Service request/reply backing is generated from the actual bounded schemas:
  26 services, 52 message roots and 65 reachable types. Each nested element has
  separate storage, strings include a terminator byte, and owners cannot copy
  their borrowed pointers. All roots bind under native sanitizers; Cortex-M7
  consumers pass 832 empty/maximum round trips for all 52 service request/reply
  types at offsets 0–7 without global heap calls. Malformed-input decoding into
  this backing, executor integration, simultaneous-message RAM fit and board
  acceptance remain unverified. Publisher backing remains unfinished.

- Checked service polling passes five complete Agent graphs and 500 idle polls.
  Injected initialization retry, initialization with uncertain live ownership,
  finalizer quarantine and polling-error diagnostic recovery also pass. All 139
  regressions pass. Quarantine keeps parents alive until isolated process exit;
  recovery, request execution and physical board operation remain unverified.
- Pinned middleware serializes service replies synchronously, but ignores the
  serializer and delivery-confirmation results. Middleware OK cannot establish
  client receipt. Buffer validation is required before reply submission; retry
  safety must use application request identity and cached outcomes.

- Control-gap inventory (2026-11-20, `docs/plan/smoothie-microros/control-gaps-inventory.md`).
  Kept local on purpose: modal G-code state (G17-G21, G53-G59, G90/G91, M82/M83,
  M120/M121), blocking waits (G4, M400), lathe cycles (G33) and ELS, laser
  arm/fire, file management shell commands, network/NTP, firmware update and
  reset, whole-file M500-M503, M922 (hand wheel), display/DRO/button box. Reason:
  they carry modal state across clients, block the command thread, can brick the
  board, or involve an operator-side safety interlock. Deferred: typed arcs, G43/G49,
  G92, M92, M306/M665/M666, M425.

- Bed-level `MEASURE` and `APPLY` stay `UNSUPPORTED` (2026-11-20): the four leveling strategies keep their grids private and exposing them needs edits to shared mainstream headers. Per-strategy table in `probing.md`.

- Motor `SET_OPTIONS` (2026-11-20): offers only the five boolean chopper options `M911.3 S2` to `S6`, one per request, because they take one 0/1 value and have no hidden defaults. `S0`, `S1` (chopper timing) and `S7` (stall guard) take several linked values with driver-side defaults and stay on the console. A digital output keeps `SET_POWER` as `UNSUPPORTED`: an on/off pin has no power level (PWM switches already accept it).

- `STOP` after a halt (2026-11-20): unchanged. Operations a halt ended are terminal (`ABORTED`), so `STOP` answers `CONFLICT`, which tells the client the work already ended; answering `OK` would hide that. Lathe, ELS and laser arm/fire stay local (spindle-sync and laser interlocks); `tools/state` already reports `armed`, `interlocks` and fault ids read-only.

## RAM and coverage plan (2026-11-21)

* B6 (calibration service, M92/M665/M666/M306/M425/M206/M207) and B7 (probe
  measure/apply, grid read-out): not implemented. They touch homing validity,
  need per-key idle-only tests, and the probe grids are private to strategies.
  Use `config/get` and `config/set` for the settings the allowlist already covers.
* B12 (G-code file upload over ROS): not implemented. It needs file transfer
  buffers in RAM and RAM is the constraint; files stay on the SD card or local.
* B8 (M221 flow): already `extruders/control` `set_factor`; no change.
* Feed override (M220) is bounded to 10 to 200 percent and scales G-code lines and
  jobs only, not typed `motion/move`. `SET_POSITION` is idle only, like G92.4, and does not mark axes homed.
* Arcs are part of `motion/move` (fields `arc_direction`, `arc_center_x/y`) to avoid a 27th service.
* The `job_list` mirror stays, so the ROS task never waits on a card scan.

## RAM plan, second pass (2026-11-22)

* A6: the middleware arena goes from 20 KB to 18 KB (SRAM_1, -2,048 B): the smallest size that keeps the
  project guard of 1.5 times the measured peak (11,688 B, test_memory_placement.py). 16 KB was refused: it would
  need that guard lowered. The operation tracker keeps 128 ordinary records, the documented history depth of
  `operations/get`. The peak comes from the simulated board against a real Agent, not a board (unverified-board).
* A7: the segment table stays at 160: the guard needs 2 times the measured peak of 79 (158). Not changed.
* A2 (remove the best-effort stream): rejected. The 11 best-effort state topics need that stream; moving them to the
  reliable stream would add retransmission buffering (a larger output history) and make a slow Agent stall
  state publishing, which is worse than losing a sample. Saving would be one MTU (1 KB) at most.
* A8 (per-call statics): partly done. The two `ResourceRegistry::Page` statics in `OutputBinding::configure` and
  `HeaterBinding::configure` now use the shared `RosScratch` buffer (they run once at startup on the ROS task, before
  any scratch user, so nothing overlaps). The other listed items are not folded: `topics`, `inbox_storage` and the
  stack frame are live across ROS-task calls, so sharing them with `RosScratch` would risk overlapping use; the
  remaining saving (2 to 4 KB of AXI, which is 413 KB free) does not justify that risk.
* A9 and A11 (stack trim and peak measurement): done on a Prime on 2026-11-26, ROS stack 6 KB with at least 3,412 B
  free and no arena or segment failures (testing.md).
