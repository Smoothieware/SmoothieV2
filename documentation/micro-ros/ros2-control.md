# `ros2_control` compatibility

**Result: unsupported in interface v1.** The firmware offers no
`ros2_control` hardware component, and none should be registered against
it. Use the typed services or the host actions (`host.md`) instead.

## What `ros2_control` expects

Checked against the upstream ros2_control documentation (controller_manager
user docs, "Handling of errors during read() and write()", "Running
controllers asynchronously"; master branch, read 2026-11-19; the Jazzy
release follows the same model):

- the controller manager calls each hardware component's `read()` and
  `write()` once per control cycle at its `update_rate` (for example
  100 Hz, a 10 ms budget for all components and controllers together);
- `write()` hands the component the current command of each claimed
  command interface (position, velocity or effort) for **this** cycle;
- an `ERROR` from `read()` or `write()` stops every controller using that
  hardware and sends it through `on_error`; an unrecoverable error
  finalises it until the plugin is reloaded.

The trajectory controllers (`joint_trajectory_controller`, which serves
`FollowJointTrajectory`) sample the trajectory every cycle and write a new
setpoint each time, then check path and goal tolerances against the state
interfaces.

## What interface v1 is

- **Finite goals, not a setpoint stream.** `motion/move` takes one target
  per axis. Smoothieware's own planner chooses acceleration, junction speed
  and timing; the client cannot say *when* a point is reached.
- **Bounded, acknowledged ingress.** Each request needs a request key,
  the control lease and a free inbox slot (8). Its receipt says only
  "queued"; the outcome comes from `requests/get`, motion completion from
  `operations/get`. The link is XRCE-DDS over UDP with retries, not a
  real-time bus.
- **Estimated state.** `joint_states` is the planner's step count at 20 Hz,
  best effort, with `joint_quality` marking it as an estimate. No encoder is
  read.

## The experiment

Question asked (plan, "`ros2_control` compatibility boundary"): can a host
adapter safely expose *asynchronous finite position goals*, with honest
step-estimate state, one planner owner, rate limits and stop semantics?

1. **Per-cycle position commands.** A `SystemInterface` must accept a new
   position every cycle. Turning each changed command into a `motion/move`
   puts 100 tiny finite moves per second through an 8-slot inbox. Each move
   is planned on its own, so the machine would decelerate between them, and
   the rate exceeds what the inbox and the lease were sized for. Dropping
   intermediate commands (send only the latest when the last move ended)
   makes the joint position lag the command by a whole move with no bound
   the controller knows about.
2. **Tolerances and feedback provenance.** The trajectory controller judges
   path and goal tolerances from the state interface. Here that state is
   the planner's own estimate of where it commanded the motors. Reporting
   it as joint position would let every tolerance check pass whether or
   not the machine moved (a skipped step, a stall), which is the "fake
   hardware that reports every command achieved" the plan forbids.
3. **Stop semantics.** `ros2_control` stops by deactivating controllers or
   writing a hold command; the board stops through `motion/control` HOLD or
   STOP, and a lost lease halts the machine. Mapping deactivation to STOP is
   possible, but an `ERROR` from `write()` (a refused or lost request)
   finalises the hardware component until the plugin is reloaded, which is
   much heavier than the board's own recoverable refusals.
4. **A narrow mode.** A component claiming only a position command
   interface, used with `forward_command_controller` instead of trajectory
   control, would avoid the trajectory tolerance problem. But it still
   receives a value every cycle and would still have to choose between
   flooding the inbox and silently lagging. It adds nothing a client cannot
   already do with `motion/move_action`, which reports real completion.

**Conclusion:** no conformant mode exists without a streaming servo
contract, and that contract conflicts with interface v1 (finite planned
moves, acknowledged requests, estimated state). Nothing was implemented.
`FollowJointTrajectory` and synchronous servo operation are not claimed.

The experiment is an analysis of the two contracts. No `ros2_control`
stack was run against a board, since no ROS 2 host or board was available.
The measured-latency part is therefore **unverified**.

## What a later version would need

A separate interface design, not an extension of v1:

- a time-stamped setpoint or segment stream (position plus time from
  start), buffered on the board, with an explicit look-ahead depth and
  underrun behaviour;
- planner ownership handed to that stream (no Smoothieware replanning
  between segments) and a defined stop ramp;
- measured position feedback (encoders) or a state interface that is
  clearly named as commanded position, so tolerances mean something;
- a transport and latency budget measured on the board.

## Host-side `FollowJointTrajectory` server

`ros2 run smoothie_host smoothie_trajectory --ros-args -p board_namespace:=NAME -p control_enabled:=true
-p joint_names:="[x]" -p joint_resource_ids:="[axis_x]" -p joint_kinds:="[linear]"` serves
`NAME/follow_joint_trajectory` (`control_msgs/FollowJointTrajectory`). It adds nothing to the firmware.

The goal's points become one `motion/move` per segment, each started only after the board reports the previous one
succeeded. The first failure, a cancel, a lost lease or an unknowable outcome (reboot, expired history) stops the run;
later segments are never sent and nothing is replayed. A cancel takes effect after the segment in flight. The board plans
each segment itself, so this is point-to-point motion between trajectory points, not a sampled position controller;
MoveIt works through it when its trajectory points are far enough apart for that to be acceptable. Run only against stand-in rclpy modules and a fake board (`ServerWiringTests`), not against a
real ROS 2 install or a board (unverified-board); the conversion, the segment sequencing and the server wiring are unit tested
(`test_host_bridges.py`).
