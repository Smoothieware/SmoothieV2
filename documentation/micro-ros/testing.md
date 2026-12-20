# Testing the micro-ROS firmware

This page explains how the micro-ROS build is tested, what the tests prove
and what still needs a board.

## Case inventory

`tests/microros/cases.csv` lists every test case. Each row has:

- the requirement it covers;
- the fixture and the board revision (`none (host fixture)` for simulation);
- the firmware source hash, the middleware archive hash and the interface
  digest it was run against;
- the command, either test modules under `tools/microros/tests/`, the parity
  check (`parity-current`) or the firmware build (`contracts-build`);
- the expected and observed result, the status and the evidence (build job
  ids).

The CSV is generated from `tests/microros/cases.py`. `source_hash` is a
SHA-256 prefix over the sorted `Firmware/` sources, so a firmware change makes
every row stale until the suite runs again.

Status is `pass` (ran and passed in simulation) or `unverified-board`
(needs a Smoothieboard and has not been run). A passing simulation row is not
a claim about hardware behavior.

## Reconciling coverage

`tools/microros/reconcile_coverage.py` checks that:

- every service in the endpoint manifest has a handler, and every topic is
  published;
- every resource family the firmware discovers is documented in
  `interface-v1.md`;
- every test module belongs to a case, and every case names existing modules;
- every `pass` row carries a job id and a source hash;
- with `--matrix`, every row of the internal verification matrix has a case.

It prints JSON lines and exits 1 on any gap. The test
`test_reconcile_coverage.py` runs it with the suite.

## Running the tests

All compilation runs on the build host. The test suite runs native fixtures
(host C++ builds of the pure cores), Cortex-M7 compiles of those cores with no
heap symbols allowed, and Python checks of the manifest, generated code and
firmware structure. The firmware build compiles the micro-ROS image in its
default (`-O2`) and debug (`-O0`) configurations and fails on any compiler
warning except the one mainstream Smoothieware already has
(`heap_useNewlib.c:60`). The parity check builds the firmware with micro-ROS
disabled and compares it with mainstream Smoothieware v2.

## What needs a board

These cases are `unverified-board`:

| Case | Needs |
|---|---|
| Shared network stack under load | ROS at full rates beside HTTP, FTP, shell, NTP and Player |
| Loop, pump and latency timing; step interrupt interference | Timing capture on the board |
| Topic bandwidth at the declared rates | Board with the pinned Agent |
| Board identity, flashing, recovery and endpoint graph | Prime2660 and Prime2590 boards |
| Physical motion, heaters, probe, outputs and tools | Board wired to a machine |

Runtime stack and heap use are reported on the `diagnostics` topic
(`memory` entry). They have not been read on a board yet.

## Memory (static, from the link map)

The ROS task has an 8 KB stack and the safety task 1.5 KB. The largest
micro-ROS buffers sit in SRAM_1 and DTCM, outside the heap region;
`test_memory_placement.py` checks this. The flash and RAM comparison with
mainstream firmware, region by region, is in `size.md`.

## Board run, Smoothieboard v2 Prime, 2026-11-26

Firmware: `-O2` `MICROROS=1` image with the watchdog (8 KB ROS stack),
Agent 2.4.3 over UDP, ROS 2 Jazzy host.

Passed:

- boot, Agent session, `info` round trip (200 calls, none lost, median 2.2 ms,
  p95 15.1 ms), `joint_states` at 20 Hz;
- control lease, G-code, moves, hold, resume, stop, fault halt, halt on lease
  loss during a move, local recovery with `M999`;
- 3 minutes with two reading clients and one moving client: no hang or reset,
  294 moves accepted, 7 lease expiries (1,000 ms lease), 51 of about 23,800
  reads lost, worst read 4 s (causes found later the same day, see below);
- Agent restarts: session back within 2 s of the Agent returning;
- free heap constant at 6,888 B over repeated runs after first use (8,288 B at
  boot); ROS stack 5,468 B free of 8,192 B at worst; arena 11,064 of
  18,432 B, 77 of 160 segments;
- `Move` action (two successes, one cancel) and the trajectory server (three
  segments);
- `ros takeover`, with the USB console in use during the session.

Behaviour to know: the board registers at most 16 control client sessions per
boot. Later new clients get `CAPACITY` until the board restarts.

Not verified on a board in this run: the watchdog reset, flashing
with the console `flash` command (verified later, see below), the other host actions, heaters, outputs,
tools, jobs and probing on real hardware, and the Prime with TMC2590 drivers.

The 6 KB ROS stack image (md5 `41dfb5a71ff48c440b2938c0fe88f282`) ran the same
day: two readers and a mover for 3 minutes (299 moves, 4 lease expiries, 38 of
about 23,900 reads lost, worst 4 s), control scripts, the `Move` action, the
trajectory server and a 20 s Agent outage. ROS stack free at worst 3,412 B of
6,144 B; free heap 10,336 B at boot and 8,936 B after use (+2,048 B against the
8 KB image); arena unchanged.

### Lost service reads: causes and fix

A client that got no reply waited 2 s and retried, up to three times. There
were two separate causes.

1. Agent 2.4.3 creates each board service's DDS request reader and reply
   writer with a history of one sample. Two clients calling one service at
   about the same time overwrote each other. In a 30 s Agent trace (message
   log), all 14 lost reads were requests missing from the Agent's input; the
   board replied to all 6,883 requests it received. Fixed by
   `microros/agent-patches/agent-replier-history.patch` (depth 16).
2. The firmware had only 2 request buffers for all services other than
   Control. Fixed by 5 buffers in total (3 for other services) and a depth
   of 3 per service.

Reads lost in 90 s per case (raw calls, no retry):

| Clients | Before | New firmware, stock Agent | New firmware, patched Agent |
|---|---:|---:|---:|
| 1 reader | 0 | 0 | 0 |
| 2, same service | 45 | 44 | 0 (and 0 in a repeat) |
| 2, different services | 0 | 0 | 0 |
| 3, different services | 45 | 0 | 0 |
| 3, same service | not run | not run | 0 |
| 2, all calling the same four services | not run | 42 | 0 |
| 4, different services | 90 | 45 | 45 |
| 6, different services | not run | 135 | 135 |
| 2 readers and a mover, 180 s | 38 | 40 | 0 (311 moves, no lease expiry) |

Remaining limit (inferred from the buffer count, not traced): with more than
3 service requests other than Control in flight at once, the board can still
drop one. Raising it costs about 2 KB of
AXI RAM per buffer and does not fit the current RAM cap. Clients should keep
the retry.

The new image was loaded with `/sd/flashme.bin` and the console `flash`
command over USB, with no button press: the first board run of that route.
The watchdog reset remains unverified.

## Buffer sharing and sizing, on a Prime (2026-11-26)

- Every topic published the same content as the previous build (boot id and heap
  figures aside) with one input, one fan output and one read-only thermistor.
  The comparison with no output or heater did not complete: that boot failed
  (see below).
- Three readers on different services and two on one service, 60 s: no lost
  read. Two readers and a mover, 180 s: no lost read, 314 moves.

## Open: some boots fail to mount the SD card

Some boots print "There was an error detected in the config.ini", stop with
step frequency 0 and load no machine modules. The file itself is intact: the
failing call is the SD card mount at boot (`f_mount` in `main.cpp`), so
`config.ini` is never read. Another `reset` usually clears the fault. The
trigger is known (below). This fork now carries a fix (below).

### Trigger

The mount reads the first sector into `fatfs.win` by DMA. That buffer is not
aligned to the 32-byte data cache line. In the failing image its last 4 bytes
(`0x24001a00` to `0x24001a03`), which end in the sector signature, share a
cache line with `vApplicationIdleHook`'s `last_time_check`. Removing the idle
hook's first write of that variable, or moving the variable to another line,
stops the failures.

Inferred, not observed: the idle task first writes the variable while the boot
task waits for the DMA, and the processor then writes the stale line back to
RAM over the 4 bytes the DMA delivered. With the write removed the variable is
still read into the cache, so the difference is that the line is no longer
modified and cannot be written back. This predicts `f_mount` error 13 (no file
system); the code was not captured. The cache invalidation in `SD_read`
(`sd_diskio_dma_rtos.c`) does not protect against an earlier write-back.

### Runs on a Prime, 2026-11-27, user configuration, plain console `reset`

| Image | Failed boots |
|---|---:|
| micro-ROS image (md5 `2356b21f26cce5ac9972caf61bc243e9`), first runs | 13 of 62 |
| Same image, run again between the two patched images below | 8 of 40 |
| Same image, idle task's first write of the variable removed (2 bytes) | 0 of 40 |
| Same image, variable moved to another cache line (address word only) | 0 of 40 |
| Same image, two message strings changed | 14 of 30 |
| Same image, three message strings changed | 7 of 25 |
| micro-ROS source with extra diagnostic code (three builds) | 0 of 90 |
| Mainstream `e9eef522` (md5 `a046c78351e90805d2b06d8bfd777069`) | 0 of 30 |

Rebuilding the current source reproduces the failing image byte for byte.

### Mainstream

The SD driver, where the fault lies, is the same as mainstream; it is not
micro-ROS code. The mainstream image has the same arrangement: the variable is
at `0x24001468` (read from the binary), and `fatfs`, placed by the same layout
(derived, not read from a link map: `0x2400121c` to `0x24001464`), ends in the
same cache line. It did not fail in 30 resets, and neither did a diagnostic
build with the same data addresses (40 resets). The shared line is needed in
the failing image, but some second condition, not identified, also matters. Any
rebuild of either firmware can hide or expose the fault.

### Fix

`SD_read` now transfers into a 32-byte aligned buffer with a whole number of
cache lines whenever the caller's buffer is not aligned, then copies the data,
so no other variable can share a line with DMA data. If memory for the whole
read is not available it reads one sector at a time, and fails the read if even
that cannot be allocated.

Checked on 2026-11-28: `test_sd_read.py` (SDC-01) passes with the fix and fails
against the previous driver; the `MICROROS=1` firmware builds at `-O2` and
`-O0`; the feature-disabled comparison with mainstream passes.

On a Prime on 2026-11-28 the fixed `-O2` image (md5
`07f4ed9e4ac9ab4e3360be254d0e17d0`) booted 40 of 40 plain resets with no boot
error and read `config.ini` correctly each time. Checksums of five other files
on the card matched those read by the previous image, and reading a 1.18 MB
file took 0.80 s with both. The first checksum command after flashing returned
nothing within 40 s; the repeats worked and the cause was not investigated.
Because any rebuild can hide the fault, these boots are not proof by themselves.

### Emulator

smoothie-bench replaces the SD card with a host folder and cannot reproduce
this fault. 600 normal boots of mainstream `e9eef522` and of the same source
with this port's network changes (micro-ROS disabled) showed no error. The
micro-ROS image cannot run in it.
