# Firmware size

This page compares the micro-ROS firmware (`MICROROS=1`) with mainstream
Smoothieware v2 at revision `e9eef522`. Both were built on the same build host
with the same Arm GCC 10.3.1 toolchain and `rake target=Prime`. The default
build is `-O2` and the debug build (`debug=1`) is `-O0`. Prime2660 and
Prime2590 use the same `Prime` image, so one comparison covers both boards.

On 2026-12-20 the optimized port used **12,288 fewer bytes of static RAM**
and **736 fewer bytes of flash** than the same checkout before the buffer,
catalog and request history changes. The debug build saved the same RAM
and 2,720 bytes of flash. The tables compare the revised port with mainstream.
A positive difference in usage reduces the remaining space by the same amount.

All three builds used the same extraction path because embedded file names
can change the debug image size. With micro-ROS disabled, the optimized
image matched mainstream plus the existing newlib heap, module registry,
flash loader and SD read fixes byte for byte. Those fixes add 632 bytes
of optimized flash or 928 bytes of debug flash and no static RAM.
The debug comparison matched symbol addresses, with differences confined
to the recorded line numbers and image checksum.

## Flash

Flash use is text plus initialized data (the copy of `.data` held in flash),
out of 2,097,152 bytes.

| Build | Mainstream | micro-ROS | Difference | Free, mainstream | Free, micro-ROS |
|---|---:|---:|---:|---:|---:|
| Default (`-O2`) | 892,756 | 1,185,080 | +292,324 | 1,204,396 | 912,072 |
| Debug (`-O0`) | 1,388,060 | 1,749,736 | +361,676 | 709,092 | 347,416 |

## RAM

Static RAM is the sum of the RAM sections in `arm-none-eabi-size -A` (the
flash loader copy held in flash is not counted). The heap (newlib and FreeRTOS) is whatever AXI SRAM is left after static
data, so the AXI row shows how much heap is lost.

Default build (`-O2`), by memory region:

| Region | Size | Mainstream | micro-ROS | Difference | Free, micro-ROS |
|---|---:|---:|---:|---:|---:|
| AXI SRAM (heap) | 524,288 | 20,200 | 89,164 | +68,964 | 435,124 |
| DTCM | 131,072 | 160 | 21,376 | +21,216 | 109,696 |
| SRAM_1 | 131,072 | 512 | 28,096 | +27,584 | 102,976 |
| SRAM_2 (Ethernet) | 131,072 | 97,984 | 97,984 | 0 | 33,088 |
| ITCM | 65,536 | 3,848 | 3,848 | 0 | 61,688 |
| Total static RAM | | 122,704 | 240,468 | +117,764 | |

In debug builds, AXI usage rises from 23,416 to 92,348 bytes (+68,932),
leaving 431,940 bytes. ITCM uses 4,320 bytes in both images. The other
regions match the default table. Total static RAM rises from 126,392
to 244,124 bytes (+117,732).

DTCM also holds the main stack at its top. The linker script reserves at
least 4 KB for it. The free columns precede runtime allocations.

### What changed in December

| Region | Bytes freed in each build | Change |
|---|---:|---|
| AXI SRAM | 6,528 | The command thread now has one 496-byte sample buffer. The linker previously emitted five 688-byte buffers, one per template instantiation. The publisher borrows names from the immutable catalog and uses a shared 2,048-byte work area. |
| DTCM | 4,736 | Parent indices save 4,096 bytes across 64 resources. Deriving block lengths from offsets saves 640 bytes across 160 memory segments. |
| SRAM_1 | 1,024 | Each of the 128 ordinary request records takes 56 bytes instead of 64. |

The five incoming request buffers, 16 sessions, two renewals per session
and 18 KiB middleware arena keep their previous limits. A fresh request
sequence skips the history search under the inbox lock. A retry still
checks both ordinary and renewal records, even after an ownership change.

Both link maps passed the RAM limits. The host tests compare behavior
without measuring board timing. These changes have not run on a Prime.

### Earlier measurements

From the `-O2` link map of an earlier build (before the later RAM reduction),
the micro-ROS objects took 154,979 bytes:

| What | Bytes | Region |
|---|---:|---|
| Middleware session, stream buffers, service and publisher tables (sized for the 26 services and 13 topics, two input and sixteen output fragments) | 38,865 | AXI `.bss` |
| Other module state: job inventory and list, command inbox, resource mirrors, topic pages, the shared ROS work buffer (3,584) | 38,969 | AXI (`.bss` and `.data`) |
| Module object, request/reply buffer and memory wrapper (160 segments) | 33,792 | DTCM |
| Operation tracker (16 sessions, 128 operations, two lease renewals per session) and middleware arena (20 KB) | 30,656 | SRAM_1 |
| Generated typesupport tables and the 33-byte type hashes rcl needs | 12,363 | AXI `.data` |
| Other library state (rcl, rcutils) | 334 | AXI `.bss` |

The ROS and safety task stacks come from the heap and are not in these
figures.

The middleware arena peaks at 11,688 bytes in 79 segments while all 26
services, 13 publishers and the wait set are created and destroyed against a
real Agent (simulated board, measured in a 64 KB test arena). The arena (18 KB since 2026-11-22) and segment table (160) keep a margin
over that for live traffic; an allocation failure is counted on the
`diagnostics` topic. Not yet measured on a board.

The tracker, arena, module, buffer and wrapper are kept out of AXI SRAM so the
heap keeps more room. The CPU only touches them; none is handed to DMA, which
cannot reach DTCM. The startup code zeroes SRAM_1 and DTCM before constructors
run.

### RAM reduction (2026-11-20)

The first complete build added +417,208 bytes of static RAM. After this work it added
+155,484 bytes (-261,724), and flash use dropped by 266,996 bytes at `-O2`:

* The micro-ROS library is built without ROS type descriptions (they are only
  read by features micro-ROS leaves out): about 130 KB of RAM.
* The firmware asks the micro-ROS typesupport for its handles directly, so
  the introspection tables and the generic dispatcher are no longer linked:
  about 40 KB.
* The operation tracker keeps the two latest lease renewals of each client
  instead of 1,024 records: about 48 KB.
* Middleware pools match the endpoints (26 services, 13 publishers, two input
  fragments), `diagnostics` is bounded to four entries of at most four short
  values, and the arena and segment table follow the measured peak.
* Topic and service work buffers of the ROS task share one 3,584-byte area.

The build checks the link map (`tools/microros/check_ram_map.py`) and fails if
type descriptions, introspection tables or the dispatcher take RAM again.

Runtime heap and stack use are reported on the `diagnostics` topic. They have
not been measured on a board yet.

## How the figures were produced

The firmware build and the parity check both save `arm-none-eabi-size`
output. The figures above come from build host jobs `6582ff70` (micro-ROS
image and link map) and `65acf345` (mainstream and feature-disabled images).

## RAM and coverage plan: measured result (2026-11-21)

Build host job `d81d81e3655748f1b45e1e2f4ea41af8` (MICROROS=1 firmware at
`-O2` and `-O0`, library archive `72b759d8…`, two identical library builds
`222b15a3…` and `921141f8…`). Compared with mainstream `e9eef522`, same board
(Prime), toolchain (GCC 10.3.1) and settings. Nothing here was run on a board
(unverified-board).

| Build | Flash mainstream | Flash micro-ROS | Difference | Static RAM mainstream | Static RAM micro-ROS | Difference |
|---|---:|---:|---:|---:|---:|---:|
| Default (`-O2`) | 892,756 | 1,186,056 | +293,300 | 153,300 | 285,760 | +132,460 |
| Debug (`-O0`) | 1,388,060 | 1,748,728 | +360,668 | 175,956 | 308,376 | +132,420 |

Flash is text plus data, RAM is data plus bss. Free flash: 911,096 (`-O2`) and
348,424 bytes (`-O0`). Warnings: one per build, the existing newlib `#warning`
(none new).

Kept link-map sections by region (`-O2`), before (`bc8a48ae`) and after:

| Region | Before | After | Change |
|---|---:|---:|---:|
| AXI SRAM (heap shared) | 111,440 | 95,753 | -15,687 |
| DTCM | 33,952 | 26,112 | -7,840 |
| SRAM_1 | 31,168 | 31,168 | 0 |
| SRAM_2 | 0 | 0 | 0 |

RAM gate: `micro_ros_ram_bytes` 155,883 to 132,356; `type_hash_bytes` 4,719 to 0.

What gave what:

* A3, typesupport tables and type hashes `const` (locked patches
  `microxrcedds-typesupport-const.patch`, `rosidl-type-hash-const.patch`): the
  micro-ROS library goes from 51,562 to 39,199 bytes of RAM (-12,363, AXI), moved to flash.
* A5, `capabilities` page of 4 resources instead of 8: the reply buffer in
  DTCM goes from 15,832 to 7,992 bytes (-7,840). Largest reply is now 6,881 bytes (was 13,633).
* A4, one job inventory table: `job_inventory` 6,220 to 3,120 bytes (-3,100, AXI).
* Costs: command inbox slot 128 to 136 bytes (arcs in `motion/move`), about +80 bytes in AXI;
  new fields in messages (feed override, PID gains, arc).
* Rejected with evidence: MTU 512 and output history 12 or 8 (see `decisions.md`).

### Final figures after the arena trim (2026-11-22)

Build host job `7718c3bb4b134db39c8350cdc43a1f23` (same library `72b759d8…`).
The micro-ROS arena is 18 KB instead of 20 KB (SRAM_1 -2,048 bytes). Nothing run on a board (unverified-board).

| Build | Flash difference vs `e9eef522` | Static RAM mainstream | Static RAM micro-ROS | Difference |
|---|---:|---:|---:|---:|
| Default (`-O2`) | +293,300 | 153,300 | 283,712 | +130,412 |
| Debug (`-O0`) | +360,668 | 175,956 | 306,328 | +130,372 |

Micro-ROS RAM by region, kept sections: AXI 95,753, DTCM 26,112, SRAM_1 29,120. RAM gate (new caps in
`jobs/contracts.sh`: total 137,000, AXI 78,000, DTCM 26,800, SRAM_1 31,600 for micro-ROS objects only): 130,308 bytes, passed.

### Final figures after the A8 trim (2026-11-22)

Build host job `340df58949d947feaaaa6c19a0bc18cb`. The two registry-page statics in `OutputBinding` and `HeaterBinding`
now use the shared scratch buffer: AXI 75,748 to 74,644 (-1,104 bytes); DTCM and SRAM_1 unchanged. These figures
replace the previous section's. Nothing run on a board (unverified-board).

| Build | Flash difference vs `e9eef522` | Static RAM mainstream | Static RAM micro-ROS | Difference |
|---|---:|---:|---:|---:|
| Default (`-O2`) | +292,260 (1,185,016 vs 892,756) | 153,300 | 282,608 | +129,308 |
| Debug (`-O0`) | +359,612 (1,747,672 vs 1,388,060) | 175,956 | 305,224 | +129,268 |

Micro-ROS RAM by region: AXI 74,644, DTCM 25,952, SRAM_1 28,608 (kept sections in the firmware map); RAM gate total
129,204 bytes, passed with the region caps.

### Figures with the watchdog and the 6 KB ROS stack (2026-11-26)

Build host job `2f397708a4d64193a93f933199d565ab`, against mainstream `e9eef522`.

| Build | Flash difference | Static RAM mainstream | Static RAM micro-ROS | Difference |
|---|---:|---:|---:|---:|
| Default (`-O2`) | +293,488 (1,186,244 vs 892,756) | 153,300 | 282,872 | +129,572 |
| Debug (`-O0`) | +361,232 (1,749,292 vs 1,388,060) | 175,956 | 305,536 | +129,580 |

Micro-ROS RAM by region: AXI 74,712, DTCM 25,952, SRAM_1 28,608; RAM gate
129,272 bytes, passed. The 6 KB stack is taken from the heap, so it does not
appear in the static figures. Run on a Prime board; see `testing.md`.

### Figures with 5 request buffers (2026-11-26)

Build host job `b80f3d9161d34517bd8a32260a1b85cc` (library `fc2b458e…`, two
identical library builds), against mainstream `e9eef522`.

| Build | Flash difference | Static RAM mainstream | Static RAM micro-ROS | Difference |
|---|---:|---:|---:|---:|
| Default (`-O2`) | +293,488 (1,186,244 vs 892,756) | 153,300 | 284,984 | +131,684 |
| Debug (`-O0`) | +361,232 (1,749,292 vs 1,388,060) | 175,956 | 307,648 | +131,692 |

Micro-ROS RAM by region: AXI 76,824 (cap 78,000), DTCM 25,952, SRAM_1 28,608;
RAM gate 131,384 bytes, passed. The extra 2,112 bytes are AXI.

The gate also caps libmicroros `.data` (20 of 64 bytes), its other RAM (41,291
of 42,000) and the job path tables (6,236 of 6,400); passed in job
`8d73f74dffb642b59092de767f0aa6d4`.

## Figures after sharing and sizing the buffers

2026-11-26, firmware job `2052184dd8094748aa122721919ba93d`, against mainstream
`e9eef522` (same board, toolchain and settings).

| Build | Flash | Static RAM | Flash vs mainstream | RAM vs mainstream |
|---|---|---|---|---|
| `-O2` | 1,185,556 | 283,560 | +292,800 | +130,260 |
| `-O0` | 1,752,340 | 306,224 | +364,280 | +130,268 |

micro-ROS static RAM: 129,968 bytes (AXI 75,408, DTCM 25,952, SRAM_1 28,608),
1,416 less than before. Output, heater and input tables moved to the heap and
are sized to the configuration: 160 bytes more heap in use with one input, 288
with one input, one output and one temperature.
