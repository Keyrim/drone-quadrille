# rc <!-- omit from toc -->

Read by: anyone who uses the commands of the pilot or the state of the
radio link, who writes the backend of another receiver, or who ports `rc`
to a node.
Changed: when the realisation of `rc` changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
  - [What it gives](#what-it-gives)
  - [The scaling](#the-scaling)
- [Variants](#variants)
- [Inside](#inside)
  - [The beat](#the-beat)
  - [The frames](#the-frames)
  - [The link and its loss](#the-link-and-its-loss)
  - [The task](#the-task)
  - [The logs](#the-logs)
- [Debt](#debt)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)

## Code

[`cpp/lib/rc`](../../../cpp/lib/rc): the commands of the pilot and the
switches of the radio, from the RC receiver. It is laid out as [imu](imu.md)
and [baro](baro.md).

### What it gives

A component uses `rc` through `RcManager`
([rc_manager.hpp](../../../cpp/lib/rc/include/rc/services/rc_manager.hpp)),
through a listener, `AbsRcListener`
([abs_rc_listener.hpp](../../../cpp/lib/rc/include/rc/services/abs_rc_listener.hpp)).
The manager is given its listeners when it is made, a fixed list, and calls
each in the order of the list: the components that take from `rc`
([logical components](../logical-components.md#diagram)) do not depend on
each other. Each listener receives one model, `RcData`
([rc_data.hpp](../../../cpp/lib/rc/include/rc/models/rc_data.hpp)):

- the state of the link, `RcState`
  ([rc_state.hpp](../../../cpp/lib/rc/include/rc/types/rc_state.hpp)), as
  [The link and its loss](#the-link-and-its-loss) says;
- the logical time of the frame: the one when the task of `rc` takes it;
- the commands, `RcCommands`
  ([rc_commands.hpp](../../../cpp/lib/rc/include/rc/models/rc_commands.hpp)),
  empty for a change of state:
  - roll, pitch and yaw, from -1 to 1, 0 in the center, positive with the
    stick to the right, forward, to the right;
  - throttle, from 0, stick down, to 1, stick up;
  - the arm switch: armed or not;
- the 14 channels as received, in µs, channel 1 first, empty with the
  commands.

A change of state is told to the listeners first, with no commands, then
the frame that made it. When a listener is called, and why a call is
short, is the contract of `AbsRcListener`, in
[abs_rc_listener.hpp](../../../cpp/lib/rc/include/rc/services/abs_rc_listener.hpp).

`RcManager::init()` returns `true` once its task and its line are started,
whatever the receiver sends. It returns `false` only on what a retry cannot
mend: no task, or a port that does not start.

### The scaling

The commands are made from the channels of a frame by
`rc::scaling::commandsOf()`
([rc_scaling.hpp](../../../cpp/lib/rc/include/rc/utilities/rc_scaling.hpp)):

- roll, pitch and yaw: (µs − 1500) / 500;
- throttle: (µs − 1000) / 1000;
- each held within its range, as a radio may go past its ends;
- the arm switch armed strictly above 1500 µs: a switch in the center is
  not armed.

No dead band and no expo: they are choices of the flight, not of the
radio. The channels, their ends and the arm threshold are constants of
[rc_constants.hpp](../../../cpp/lib/rc/include/rc/constants/rc_constants.hpp)
until `params` exists ([debt](#debt)):

| Constant                                                           | Value                         | Why                                                                                      |
| ------------------------------------------------------------------ | ----------------------------- | ---------------------------------------------------------------------------------------- |
| `ROLL_CHANNEL`, `PITCH_CHANNEL`, `THROTTLE_CHANNEL`, `YAW_CHANNEL` | 1, 2, 3, 4                    | The order of FlySky by default.                                                          |
| `ARM_CHANNEL`                                                      | 5                             | The arm switch, as the owner recalls it on the radio.                                    |
| `CHANNEL_MIN_US`, `CHANNEL_CENTER_US`, `CHANNEL_MAX_US`            | 1000, 1500, 2000 µs           | The ends of the sticks of the radio, as set.                                             |
| `ARM_THRESHOLD_US`                                                 | 1500 µs, armed strictly above | The center: a switch in the center is not armed.                                         |
| `LOSS_TIMEOUT`                                                     | 200 ms, on the system clock   | The loss timeout of the [failsafe](../../specs/scenarios/failsafe.md#prerequisite-lost). |

The order of the sticks, their signs and the channel of the arm switch are
checked on the bench ([risks](#risks)). A stick that goes the wrong way is
reversed on the radio, as FPV radios are set, not in `rc`: the settings of
the radio that `rc` expects are in
[hardware](../../hardware/hardware.md#rc-receiver-and-fpv-radio).

## Variants

`rc` is made of the layers of [imu](imu.md#variants), so that the receiver
can change with nothing above it changing:

- `RcManager`, generic, built on every node: it knows no receiver and no
  protocol.
- A backend, behind `AbsRcBackend`
  ([abs_rc_backend.hpp](../../../cpp/lib/rc/include/rc/services/abs_rc_backend.hpp)):
  the protocol of one receiver, which turns what its line brings into
  frames, and tells them to its listener, `AbsRcBackendListener`
  ([abs_rc_backend_listener.hpp](../../../cpp/lib/rc/include/rc/services/abs_rc_backend_listener.hpp)).
- The task, a [worker](worker.md), given by the program.

| Backend       | What it is                                                                                                                             |
| ------------- | -------------------------------------------------------------------------------------------------------------------------------------- |
| `IbusBackend` | The [FS-A8S](../../hardware/hardware.md#rc-receiver-and-fpv-radio) in iBUS, over a port of [uart](uart.md). Portable code.             |
| TBD           | The simulated radio, which plays the radio of a simulated drone; blocked by the model of a drone for Gazebo, which does not exist yet. |

On the flight controller board, the program makes a `UsartPort` of UART4,
at `IbusBackend::BAUD`, with a receive ring of
`IbusBackend::RECEIVE_RING_SIZE` and no send ring: `rc` only listens to the
receiver. It gives that port to `IbusBackend`, and the manager a
`FreeRtosWorker` with the priority and the stack of
[rc_task.hpp](../../../cpp/lib/rc/include/rc/stm32f405/rc_task.hpp). That
header is the only code of `rc` for the board, in `stm32f405/`: the rest
builds on every node and is tested on the laptop, over `FakeUartPort` of
[uart](uart.md#variants) and `ManualWorker` of [worker](worker.md#variants).

`rc` is not in the program `flight-controller` yet: it joins it with
`flight`. It runs in its test program, `rc-board-check`, described in
[tests](../../process/tests.md#manual-tests).

## Inside

### The beat

1. The DMA writes the bytes of the receiver into the receive ring of the
   port.
2. At the end of each frame the line goes idle, and the interrupt of the
   port tells the backend, which tells the manager: the manager posts that
   bytes came, and wakes the task of `rc`. The half and the end of the ring
   do the same.
3. In the task, the backend takes the bytes and gives each valid frame; the
   manager starts the countdown of the loss again, scales the frame, and
   calls the listeners.
4. The end of the countdown posts that it ended, and wakes the same task.

In the task, the frames are taken first, then the end of the countdown: a
frame taken in the same turn starts the countdown again, so that its end,
taken next, is ignored. The end is taken by `takeCountdown()` of
[time](time.md#risks): an end that comes after a frame started the
countdown again is ignored too.

### The frames

iBUS has no official specification: `rc` reads it as the decoders of
Betaflight and of ArduPilot do
([context](../../specs/context.md#outside-elements)). The line is at
115200 baud, 8N1, not inverted (`IbusBackend::BAUD`). A frame of 32 bytes
comes about every 7 ms:

| Bytes   | What                                                                                            |
| ------- | ----------------------------------------------------------------------------------------------- |
| 0       | `0x20`, the length of the frame.                                                                |
| 1       | `0x40`, a frame of channels.                                                                    |
| 2 to 29 | The 14 channels, 2 bytes each, low byte first. The 12 low bits of each are its width, in µs.    |
| 30, 31  | The checksum, low byte first: `0xFFFF` minus the sum of the 30 bytes before it.                 |

Some receivers send the channels 15 to 18 in the 4 high bits of the
channels, as Betaflight reads them: `rc` ignores them, as it needs 5 of
the 14.

`IbusDecoder`
([ibus_decoder.hpp](../../../cpp/lib/rc/include/rc/services/ibus_decoder.hpp))
finds the frames in the stream of bytes, whatever the cut of the reads: a
frame split across two reads or across the end of the ring, two frames in
one read, bytes lost on the line. It is pure, and holds the bytes of the
frame being received, one frame at most, in fixed storage. A frame is valid
on its header and its checksum only: its values are held within their
range by the scaling, not checked. A header followed by a wrong checksum is
dropped, and the search for a header starts again after its first byte, so
that a real frame that starts inside it is found.

`IbusBackend`
([ibus_backend.hpp](../../../cpp/lib/rc/include/rc/services/ibus_backend.hpp))
reads the port in the task: `take()` gets the bytes received since its last
call, in place in the ring, feeds them to the decoder, and tells the
manager each valid frame, `onFrame()`, and each frame dropped,
`onFrameDropped()`. Its receive ring holds 4 frames, about 28 ms of the
line: the task, woken at each frame, takes them well before the DMA writes
over them.

`counters()` of the backend gives what it counted since the power-up,
`RcBackendCounters`
([rc_backend_counters.hpp](../../../cpp/lib/rc/include/rc/models/rc_backend_counters.hpp)):

- `validFrames`, the frames with a right checksum;
- `droppedFrames`, the frames with a wrong checksum;
- `skippedBytes`, the bytes outside any checked frame, skipped while a
  header is searched: garbage, or what is left of a frame whose header was
  lost. The bytes of a dropped frame count in `droppedFrames` only;
- `overruns` and `lineErrors`, those of the port.

### The link and its loss

| State       | Lasts                                                                                                     |
| ----------- | --------------------------------------------------------------------------------------------------------- |
| `STARTING`  | From the start until the first valid frame, with no timeout: a radio off from the power-up is not `LOST`. |
| `RECEIVING` | From a valid frame, as long as one comes within `LOSS_TIMEOUT`.                                           |
| `LOST`      | From `LOSS_TIMEOUT` with no valid frame, until the next valid frame.                                      |

The loss timeout is a countdown of [time](time.md) on the system clock, as
a timeout on a communication ([concepts](../concepts.md#time)), started
again at each valid frame. When it ends while `RECEIVING`, `rc` is `LOST`:
the listeners are told once, with no commands. The first valid frame after
it makes `rc` `RECEIVING` again. A frame dropped does not start the
countdown again: a line that brings only wrong frames is lost too.
`STARTING` is never told: the listeners hear of `rc` at its first frame.

The loss by silence is needed whatever the receiver does when the radio is
off: a receiver unplugged, dead, or whose wire is cut falls silent. With
the failsafe of the radio off on every channel
([hardware](../../hardware/hardware.md#rc-receiver-and-fpv-radio)), the
FS-A8S is expected to fall silent when the radio is off too
([risks](#risks)).

### The task

`rc` has a task of its own, a [worker](worker.md): `FreeRtosWorker` on the
board, its priority and its stack in
[rc_task.hpp](../../../cpp/lib/rc/include/rc/stm32f405/rc_task.hpp). Its
priority is the one of the task of [baro](baro.md#the-task), just below the
one of [imu](imu.md#the-task): its work is short, a frame every 7 ms.
Which of `rc` and the control loop goes first is decided with the control
loop, when `rc` joins `flight-controller`. Its stack, 1024 words, is set
before any measure: TBD, the stack from what `rc-board-check` measures;
blocked by the bench.

### The logs

A failure that repeats is logged at its first occurrence only, the rule of
a run of [baro](baro.md#the-logs): at the rate of the frames, a line per
failure would flood the link of the logs. As built, in
[rc_manager.cpp](../../../cpp/lib/rc/src/services/rc_manager.cpp):

| What                           | Logged                                                                                               |
| ------------------------------ | ---------------------------------------------------------------------------------------------------- |
| The first valid frame          | One info: `receiving`.                                                                               |
| The link is lost               | One warning, with the time since the last valid frame and the frames dropped since it.               |
| `RECEIVING` again after a loss | One info: `receiving again`.                                                                         |
| A frame dropped                | A warning for the first one of a run, nothing for the next ones: the backend counts them.            |
| `init()` fails                 | One error: no task, or no line.                                                                      |

A run of dropped frames starts each time `rc` enters `RECEIVING`: at its
first valid frame, and at the first one after a loss. While `LOST`, the run
that began at `RECEIVING` goes on: nothing more is logged if a frame
dropped was logged already. A frame dropped while `STARTING` is logged
once too, as a noisy line at power-up is a failure. The state is named by
`rcStateName()`.

## Debt

- The system error of a lost radio link. TBD; blocked by the system errors
  of [diag](diag.md), which has none yet.
- The channels, their ends and the arm threshold as parameters: constants
  until `params` exists, TBD; blocked by `params`.
- The simulated radio, another backend ([variants](#variants)). TBD, as
  for [imu](imu.md#variants); blocked by the model of a drone for Gazebo.
- The task is a [worker](worker.md) rather than the active object that
  [technology](../technology.md#choices) leaves TBD, as for
  [imu](imu.md#debt).

## Rules not followed

- [CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected):
  `IbusBackend` detects a frame dropped, but does not log it. It tells the
  manager, `onFrameDropped()`, which logs the first one of a run: only the
  manager knows the state of the link that the rule of a run needs.

## Risks

- The sum of 16 bits of iBUS misses some errors, as two that cancel out: a
  wrong frame that passes could flip the arm switch for one frame. Whether
  a component that acts on the arm switch asks for two frames in a row is
  its own design.
- iBUS comes from the decoders of Betaflight and ArduPilot, not from a
  specification: the 12 low bits of a channel, the frame every 7 ms.
- Whether the FS-A8S falls silent when the radio is off, with its failsafe
  off, is TBD; blocked by the bench, by `rc-board-check`. If it goes on
  sending, its last values or values set on the radio, its frames never
  stop and `rc` never loses the link: a detection of those values is then
  added on top of the silence, a step that comes back to the owner.
- The order of the sticks, their signs, and the channel of the arm switch
  are TBD; blocked by the bench, by `rc-board-check`.
- Bytes that the DMA writes over before the task takes them are not
  counted ([uart](uart.md#risks)): they show as frames dropped or missing.
- The task of `rc` adds its stack to the RAM of the board.
