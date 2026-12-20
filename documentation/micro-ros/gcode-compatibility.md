# Compatibility G-code (`gcode/send`)

`gcode/send` runs one G-code line, as if typed on the console, for clients
that still speak G-code. It is off by default, needs `allow_control` and
`allow_gcode` in `[micro-ros]`, and the caller must hold the control lease.
The typed services (`motion/move`, `heaters/control`, `jobs/control`, ...)
remain the supported interface: they report real completion, this service
does not. Not run on a board yet.

## The line

- 1 to 120 bytes of printable ASCII. CR, LF, NUL, tab and other control or
  non-ASCII bytes are refused at once (`INVALID` in the receipt), so one
  request can never carry two lines.
- It must start with `G`, `M`, `T` or `N` followed by a digit. Shell
  commands (`ls`, `play`, `config-set`, `flash`, `reset`, ...), `$`
  commands and the realtime characters `!`, `~`, `?` are refused.
- Every `G` and `M` code on the line must be in the list below; one code
  outside it refuses the whole line (`UNSUPPORTED` in `requests/get`).
  Parenthesised comments are skipped, `;` ends the line, an unclosed `(`
  refuses it.

| Allowed | Codes |
|---|---|
| Moves and modes | G0 G1 G2 G3, G10, G17 G18 G19, G20 G21, G28, G53 to G59, G90 G91 G92 |
| Spindle, laser, coolant | M3 M4 M5, M7 M8 M9 |
| Motors | M17 M18 M84, M82 M83 |
| Temperatures and fans | M104 M140 (set, no wait), M105, M106 M107 |
| Reports | M114 M115 M119 |
| Tuning (not saved) | M204 M205 M220 M221 |
| Halt | M112 |
| Tools | T0 to T9 |

Refused on purpose: file and print codes (M20 to M39), configuration save
and load (M500 to M503), firmware update (M997), halt recovery (M999, use
`faults/control`), suspend and resume (M600, M601, use `jobs/control`),
probing, leveling and lathe codes (G30 to G38, typed services), and the
blocking waits G4, M109, M190 and M400, which would hold the command
thread (use `heaters/wait`).

## What the result means

The line runs on the firmware's command thread, after the requests queued
before it, exactly like a console line; nothing goes through the console
message queue. It is refused with `BUSY` while a typed operation, a tool
cycle or a file runs, and with `FAULTED` while the machine is halted.

The request starts an operation (`gcode/send` family) that ends at once:

- `SUCCEEDED`: a module handled the command. For a move this means the move
  was **queued**, not executed; `completed_fence` stays 0. Wait on
  `motion/state` or a typed operation for real completion.
- `FAILED` with `UNSUPPORTED`: no module handled the line.

`operations/get` returns the command's console output in `output_tail`:
the **last 256 bytes**, with `output_truncated` true when more was written
and `details` `output_bytes` (total bytes written). The output is kept in a
firmware buffer for the last four `gcode/send` operations; nothing in the
firmware reads or parses it.

## Legacy console lines

While a ROS client holds the lease, console, telnet, websocket, Player,
button-box and switch lines that could move or change the machine get
`error:Busy - a ROS client holds machine control; ...`; reports, `M112`,
`M999` and `ros takeover` still run (see `interface-v1.md`). Without a
lease every console line runs as before; with micro-ROS not built in the
firmware is byte-identical to mainstream.

With micro-ROS built in, two legacy senders also get a length check before
the console queue (132 bytes per line): a line typed in the shell's
line-edit mode longer than 131 characters is refused with
`error:Discarding long line`, and a button-box action from `config.ini`
that is too long is not sent. Console, telnet and Player lines were already
bounded.
