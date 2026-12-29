# esc <!-- omit from toc -->

Read by: anyone who sends commands to the motors, who writes the backend of
another ESC, or who ports `esc` to a node.
Changed: when the realisation of `esc` changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
- [Variants](#variants)
- [Inside](#inside)
  - [The frame](#the-frame)
  - [The rate of the frames](#the-rate-of-the-frames)
  - [The hold](#the-hold)
  - [The reports](#the-reports)
  - [The logs](#the-logs)
- [Debt](#debt)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)

## Code

[`cpp/lib/esc`](../../../cpp/lib/esc): the commands of the four motors, sent
to the ESC, and what the ESC reports of them. A component uses it through
`EscManager`
([esc_manager.hpp](../../../cpp/lib/esc/include/esc/services/esc_manager.hpp)).

`send()` takes `EscCommands`
([esc_commands.hpp](../../../cpp/lib/esc/include/esc/models/esc_commands.hpp)),
one command for each output of the ESC:

| Command                                   | The motor                                                   |
| ----------------------------------------- | ----------------------------------------------------------- |
| 0, or under                               | Is stopped.                                                 |
| Above 0, however small, up to 1           | Is told to turn, at full speed at 1. Above 1 is taken as 1. |
| One of the four not a number, or infinite | The four are stopped.                                       |

`send()` never waits: `esc` has no thread, and keeps the commands going by
itself until the next ones, for [a time](#the-hold) at most. The motors are
stopped until the first one.

`init()` returns `false` when the backend does not start.

`reports()` gives the last report of each output, `EscReports`
([esc_report.hpp](../../../cpp/lib/esc/include/esc/models/esc_report.hpp)). An
output has a report only when the reports are started and its last answer was not
[dropped](#the-reports). Else it has none, rather than a report of zeros.
`answerCounts()` counts, for each output, the requests and how their answers were
judged.

## Variants

`esc` is made of two layers, so that the ESC can change with nothing above it
changing:

- `EscManager`, generic, built on every node: it knows no ESC and no protocol.
- A backend, behind `AbsEscBackend`
  ([abs_esc_backend.hpp](../../../cpp/lib/esc/include/esc/services/abs_esc_backend.hpp)):
  what carries the commands.

| Backend            | What it is                                                                                                                        |
| ------------------ | --------------------------------------------------------------------------------------------------------------------------------- |
| `Tim3DshotBackend` | The [outputs](../../hardware/hardware.md#esc) of the flight controller board, in DShot300. Its target: `quadrille-esc-stm32f405`. |
| `SimEscBackend`    | The ESC of a simulated drone, in [sim](sim.md#the-simulated-esc).                                                                 |

Only the backend of the board knows DShot: no frame is seen in simulation.
What needs no register, the [frame](#the-frame),
[which one leaves](#the-rate-of-the-frames) and [the reports](#the-reports),
builds on every node and is tested on the laptop.

The reports come by a third piece, `EscReportLine`
([esc_report_line.hpp](../../../cpp/lib/esc/include/esc/services/esc_report_line.hpp)),
made over a [UART port](uart.md) and what takes the requests, and given to
`EscManager`. A manager made without one has no report: so it is in simulation,
where the ESC has no telemetry line.

The test programs of `esc` are `esc-board-check`, which turns the
[motors on the bench](../../process/tests.md#motors-on-the-bench) and reads the
telemetry of the ESC, and `motor-sim-check`, in
[simulation](../../process/setup.md#simulation).

## Inside

### The frame

The frame is the one of the [contract](../../specs/context.md#outside-elements)
of the ESC, the request of its telemetry included. A command of 0 is the value 0;
one above 0 is a value from 48 to 2047, in proportion. The values from 1 to 47 are
orders to the ESC, as to turn the other way: `dshotValueOf()`
([dshot_frame.hpp](../../../cpp/lib/esc/include/esc/utilities/dshot_frame.hpp))
never gives one.

A request
([abs_esc_requester.hpp](../../../cpp/lib/esc/include/esc/services/abs_esc_requester.hpp))
asks one output for its telemetry: it sets the telemetry bit of that output, and
the checksum with it, in the next frame that leaves, and in that one only. The
same frame sent again asks nothing. It is no command: the value sent to the motor
stays, no frame starts for it, and [the hold](#the-hold) does not restart. Only
the backend of the board takes one.

TIM3 makes the bits of the four outputs. At each bit, one request to the DMA
writes its four compare registers: the four frames leave together, with one
stream. The other way, a stream for each output, needs that of CH4, which
[uart](uart.md#variants) has.

The DMA is never circular: each frame is started by the program, so that one that
is stuck sends nothing.

### The rate of the frames

The frames have a rate of their own, whatever the rate of the commands.
`DshotPacer`
([dshot_pacer.hpp](../../../cpp/lib/esc/include/esc/services/dshot_pacer.hpp))
says which one leaves:

- a new command leaves at once, or at the end of the frame on the lines: only the
  last one sent waits for it;
- without a new command, the same frame leaves again `FRAME_PERIOD` after its
  last start, by an interrupt of TIM6.

A frame still on the lines when the next one is due is cut, and an error of the DMA
cuts the one it falls on: the next `send()` fails, and does not say which of the two
happened. `Tim3DshotBackend`
([tim3_dshot_backend.hpp](../../../cpp/lib/esc/include/esc/stm32f405/tim3_dshot_backend.hpp))
gives a count of each, `lateFrames()` and `dmaErrors()`, which a program that sends no
command can read. `AbsEscBackend` has neither: another ESC may have no DMA.

The two times of `esc` are constants of
[esc_timings.hpp](../../../cpp/lib/esc/include/esc/constants/esc_timings.hpp):

| Constant       | Value  | Why                                                                                                                                                                                                                                                                     |
| -------------- | ------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `FRAME_PERIOD` | 220 µs | About 4.5 kHz, over the 1 kHz that the manual of BLHeli_32 asks for at 48 MHz. This minimum rises with the clock of the ESC, not known for ours. With a command each millisecond, no frame is on the lines when the next one comes: at 200 µs, one would start with it. |
| `COMMAND_HOLD` | 30 ms  | Three turns of the [control loop](../../decisions/0007-the-control-loop-in-a-thread-of-its-own.md#decision) at its slowest, 100 Hz, and well under the 100 ms of [QG-1](../../specs/context.md#quality-goals).                                                          |

### The hold

A command holds until the next one, for `COMMAND_HOLD` at most. Then the four
motors are stopped. The first `send()` after it sends stops in the place of its
commands, and answers `SILENT`; the next one is taken as before. On the board, the
hold is counted in frames sent, not in time: it stands still while none leaves.

| What happens                                       | What the ESC gets                                                                                     | The motors stop                                                                                      |
| -------------------------------------------------- | ----------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------- |
| The thread that sends the commands is stuck        | Stops, from the interrupt                                                                             | After `COMMAND_HOLD`.                                                                                |
| The interrupts, or the whole processor, are stuck  | Nothing                                                                                               | By the ESC itself, once no frame comes ([hardware](../../hardware/hardware.md#esc)).                 |
| A debugger halts the processor, then lets it go on | Nothing, then the same command again                                                                  | As above during the halt. Then they turn again: the hold and the program go on from where they were. |
| The board is reset, or flashed                     | Nothing, until `init()`: the four pins are floating inputs, and the board does not hold the lines low | TBD: what the ESC makes of lines that float; blocked by a measurement on the bench.                  |

### The reports

The ESC answers on one line, its telemetry line, in the bytes of its
[contract](../../specs/context.md#outside-elements). A turn, made by
`turnReports()`, judges the bytes received since the turn before as the answer
of the output asked then, and [asks](#the-frame) the next output: the four in
turn. `esc` waits for no answer: the time between two turns is what the ESC has
to give it.

An answer is judged by the first of these that applies, as in
[esc_answer_decoder.hpp](../../../cpp/lib/esc/include/esc/utilities/esc_answer_decoder.hpp):

| Bytes received                             | The answer                                  |
| ------------------------------------------ | ------------------------------------------- |
| None                                       | Dropped.                                    |
| Fewer or more than the ten of an answer    | Dropped.                                    |
| The last is not the checksum of the others | Dropped.                                    |
| Ten at 0                                   | Dropped.                                    |
| Any other ten                              | Kept: it is the report of the output asked. |

Ten bytes at 0 have a right checksum, as that of nine bytes at 0 is 0: they
would make a report of 0 V, from an ESC that has to be powered to answer. A
dropped answer takes the report of its output away: while the turns go on, a
report is never older than one round of the four.

`startReports()` starts the line, apart from `init()`: a line that does not
start leaves the motors running, with no report.

`turnReports()` and `send()` may come from two threads. In `EscManager`, they
share nothing that changes; the backend of the board takes a request of the line
from any thread, beside a `send()`.

### The logs

A failure that repeats is logged when it starts and when it ends, never at each
`send()`. As built, in
[esc_manager.cpp](../../../cpp/lib/esc/src/services/esc_manager.cpp):

| What                                                          | Logged                                                                          |
| ------------------------------------------------------------- | ------------------------------------------------------------------------------- |
| `init()` fails                                                | One error: the backend is busy, or has no output.                               |
| `startReports()` fails                                        | One error: there is no telemetry line, or it is busy.                           |
| An answer of the ESC is dropped                               | Nothing: `answerCounts()` counts it.                                            |
| A hold ended                                                  | One warning, at the next `send()`.                                              |
| A command is not finite                                       | One error for the first one of a run, then one info at its end, with its count. |
| Frames were lost, before the commands of a `send()` or theirs | The same.                                                                       |

## Debt

- The backend of the board is written from documents. On the
  [bench](../../process/tests.md#manual-tests), the frames that the chip reads on its own
  pins, those that ask included, are those of this page, and the ESC follows the commands.
  TBD: the lines during a reset and a flash, and once the processor is stuck; blocked by a
  logic analyser on the bench.
- The ESC has never answered. Asked on the
  [bench](../../process/tests.md#manual-tests), powered, the motors stopped, it sent not one
  byte: every report is empty. The port receives, but the line looks wired to nothing
  ([hardware](../../hardware/hardware.md#wiring)). TBD: why; blocked by the check of that
  wire, then, if it is good, of the settings of the ESC.

## Rules not followed

- [CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected):
  the backends and `EscReportLine` log nothing. They return their failure, which
  the manager logs, or count it: in an interrupt, where nothing can be logged, or
  for a dropped answer, which may repeat at each turn.

## Risks

- **An answer names no output.** The bytes received between two turns are taken
  for the answer of the output asked at the first. One that arrives more than one
  turn after its request goes to the next output: alone, it is kept as the report of
  that one; with the answer of that one, both are dropped, as their size is wrong. An
  ESC always late by one to two turns shifts every report by one output, with every answer counted valid.
  TBD: how long the ESC takes to answer; blocked by its first [answer](#debt).
- **A stuck processor** sends no frame. The reset that the
  [failsafe](../../specs/scenarios/failsafe.md#other-triggers) asks for then does not
  exist yet: no watchdog of the chip is started. Until it does, only the ESC can stop
  the motors ([the hold](#the-hold)): how long it takes is a TBD of
  [hardware](../../hardware/hardware.md#esc).
- **A hold that ends during a `send()`**, between the moment it reads the silences and the
  moment the backend takes the commands, lets one turn of them pass, 1 ms with the control loop:
  the next `send()` answers `SILENT`. It needs a `send()` that comes just as `COMMAND_HOLD`
  ends.
- **The other streams of the DMA** may delay the write of the four registers,
  which must be done within a bit: the stream works in direct mode, without the
  FIFO. Those that [receive](uart.md#variants) the radio and the telemetry of the
  ESC have the same priority, and win a tie, as their numbers are lower.
  `flight-controller`, which runs `esc` with the sensors and the radio, and logs
  the frames lost, lost none on the [bench](../../process/tests.md#manual-tests)
  without the telemetry line of the ESC; but a write that comes late between two bits is
  not counted. TBD: the frames lost with that line, and the bits of the frames under
  that load; blocked by a measurement of the lines on the bench. If
  they suffer from it, the radio gives its stream up and is read by interrupts:
  decided by the owner.
- **The high part of a bit** is not the same in the two codes of the
  [contract](../../specs/context.md#outside-elements), and neither gives a tolerance.
  `esc` has the default one of ArduPilot, 3/8 of the bit for a 0 and 6/8 for a 1;
  Betaflight has 7/20 and 14/20.
- **The cut of a late frame**, or an error of the DMA, sets TIM3 up again from its
  reset. No check makes either happen.
- **The request of the telemetry** changes two bits of a burst: they are set
  before its frame starts, by an interrupt of the frames or by `send()` in its
  critical section, and taken back in an interrupt once the frame is over, or just
  before a late one is cut, which the DMA may still be reading.
- **A request while a motor turns** was never sent to the ESC powered. While the turns of
  the reports go on, the ESC is asked all the time, the drone in flight too. TBD: that
  the motors turn as they do with no request; blocked by the `w` of
  [the motors on the bench](../../process/tests.md#motors-on-the-bench), to be done before
  the first flight.
- `quadrille-esc-stm32f405` defines the handlers of DMA 1 stream 7 and of TIM6 in
  every program that makes the backend. A later user of one of them, in such a
  program, gets a link error.
