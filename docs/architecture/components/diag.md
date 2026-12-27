# diag <!-- omit from toc -->

Read by: anyone who logs from a component, or who ports `diag` to a node.
Changed: when the realisation of `diag` changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
- [Variants](#variants)
- [Inside](#inside)
- [The log of the ground](#the-log-of-the-ground)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)
- [Debt](#debt)

## Code

[`cpp/lib/diag`](../../../cpp/lib/diag): the logs. The system errors are
TBD; blocked by the first component that raises one.

Why a stream: [ADR-0004](../../decisions/0004-the-logger-of-cpp.md).

## Variants

One sink per node, behind `AbsLogSink`, each in its own target, which the
program links:

| Sink                   | Target                     | Writes to                                                                                                      |
| ---------------------- | -------------------------- | -------------------------------------------------------------------------------------------------------------- |
| `StdoutLogSink`        | `quadrille-diag-linux`     | The console of the program on the laptop: one `write()` per line.                                              |
| `RttLogSink`           | `quadrille-diag-stm32f405` | SEGGER RTT, up-buffer 0, read through the J-Link: a line that does not fit is dropped.                         |
| `UsbSerialJtagLogSink` | `quadrille-diag-esp32c3`   | The USB serial port of the Wi-Fi module, through its driver, with no wait: a line is dropped when no PC reads. |

On the Wi-Fi module, the console of ESP-IDF is left on the port as it is,
not moved to the driver: through the driver, it would wait up to 50 ms per
character when no PC reads, for every message of ESP-IDF. How to read the
logs of each node: [setup](../../process/setup.md#logs).

## Inside

A component gets the `DiagManager` and makes its `Logger` with
`createLogger()`; a service of the component makes its own under it with
`createSubLogger()`. The loggers are members of their owners, made at
start-up, and linked into a list of the manager, so nothing is allocated
and `findLogger()` finds each one by its path, `baro.i2c`. A logger with no
level of its own follows its parent, read at each log; the root starts at
the minimum compiled.

A log is a `LogStream`, on the stack of its caller: both times, read from
the managers of the `time::Clocks` that `DiagManager` is given, the
level, the path and the text, in a buffer of `LINE_SIZE` bytes, written to
the sink in one call at the end of the statement. Below the minimum level
compiled, `QUADRILLE_LOG_MIN_LEVEL` of
[default.cmake](../../../cpp/config/default.cmake), a logger returns a
`NullLogStream`, which the compiler removes with its text.

## The log of the ground

The lines of every program end in one file on the laptop, the log of the
ground: those of the simulated drone, and those of the flight controller
board and of the Wi-Fi module, which start `datalink` and send their lines
as the simulated drone does. They are also read over RTT and USB
([setup](../../process/setup.md#logs)). A program adds its sinks once
`DiagManager` is started, with `addSink()`: up to `ADDED_SINKS` beside the
sink given to the constructor, each started when it is added, and never
removed.

The sinks and the receiver of the log of the ground are in
`quadrille-diag-ground`, which links `quadrille-datalink`. The core
`quadrille-diag` stays free of `datalink`, which logs through it: no cycle
between the targets.

- On a node that sends its logs to the ground: `GroundLogSink`. It sends
  each line, as a `LogLine` with the system time of the line
  ([log_line.proto](../../../cpp/lib/diag/proto/log_line.proto)), through
  the [reliable delivery](datalink.md#the-reliable-delivery) of
  `datalink`, by a `OneOfTypeSender` on the first `backend` heard, over
  slots its program gives: each line is held while no `backend` is heard,
  and until the `backend` acknowledges it. The `backend` is named here, by
  the component that wants its lines on the ground, not in `datalink`. A
  line that finds the slots full is counted, and the count is sent before
  the next line kept, as a warning of `diag`. `counters()` gives, from any
  thread, what the sink refused or dropped: the program of the drone sends it
  to the ground as a group of [telemetry](telemetry.md#the-counters-of-datalink).
  It is made and added once `datalink` is started.
- On the laptop: a `FileLogSink` opened on the file, and a `GroundLogWriter`,
  which writes to it the lines of the laptop and those of the other nodes.
  The console of the `backend` shows its own lines only: those of a node are
  read on the node, or in the file.
- On the `backend`: a `LogReceiver`, which receives the records of
  `LogLine` through a `ReliableReceiver` of `datalink`, over a stream per
  node of the table of the `backend` its program gives, and gives each
  line to the `GroundLogWriter` in the thread of `datalink`, one `write()`
  per line, before the line is acknowledged: a line acknowledged is in the
  file. The lines reach the file in the order they come, not the order
  they were written: the display time sorts them.

A line of the file starts with a prefix that the node never wrote: its
display time in Unix seconds with six decimals, its type, its identity in
hexadecimal, then the line as its node wrote it. A negative display time is
written as its sign and its magnitude. When the display time of a line is not
known, `+` then the system time of its node stands for it. A line of a board
shows `+` and its system time until the ground gives the board its display
offset. TBD: the ground giving the boards their display offset; blocked
by the owner's choice to leave it for later. A line of the file is never parsed.

What a node sends is not trusted: its text is made one line of the file, its
end of line taken off, an end of line or a carriage return inside it replaced
with a space, and one end of line appended, within `LINE_SIZE`. A display time
that overflows when the display offset of the node is added to the system time
of the line is unknown, and the line is written with its system time.

`GroundLogSink::write()` is called from any thread, the thread of
`datalink` included, when `datalink` itself logs, its lock released
([datalink](datalink.md#the-thread-and-the-lock)): it logs nothing, as its
log would come back to it.

The lines written before `datalink` starts reach the sink of their node
only, not the ground: the sinks are added once it runs. Each board starts
`datalink` in its program, after `diag`, with its identity read from its
hardware ([datalink](datalink.md#nodes)), and adds its `GroundLogSink` over
64 slots. When the start fails, the program logs the error on its own
port, and its lines stay on that port. On the flight controller board,
nothing is relayed anyway, and the components of the drone do not start
either ([telemetry](telemetry.md#debt)). On the Wi-Fi module, a start that
fails, or no network configured, relays nothing; a sink that cannot be
added leaves `datalink` running, which relays the drone data.

The Wi-Fi module relays the lines of the flight controller board without
holding them, and sends its own through its `GroundLogSink`. A line it
cannot send on, the Wi-Fi being down, is sent again by the board, which
holds it until the `backend` acknowledges it.

## Rules not followed

- [CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected):
  a sink that fails to start cannot log it: `DiagManager::init()` returns
  the failure, and the program stops.
- [CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected):
  `GroundLogSink` logs nothing when it fails to keep a line: the log would
  come back into it, through `datalink` that logs from its own thread. The
  failure is counted, and reported in the lines that follow.

## Risks

- An argument that calls a function is evaluated even when its log is
  stripped at compile time.
- The line of a log is on the stack of its caller: a function that holds a
  compiled log reserves about 190 bytes while it runs, whether its log
  runs or not. A log that runs through `GroundLogSink` adds about 750
  bytes below it, estimated: the sink, the sends of `datalink` and the
  encoding of the record. The stack of a task grows with the functions
  that log on its deepest path, and with the minimum level compiled. The
  tasks that run the sink, with the margins left on the bench, are in
  [datalink](datalink.md#the-memory).
- The loggers are made at start-up, in one thread: their list is not
  guarded, and a logger made while another thread logs or looks for one is
  not supported.
- On the Wi-Fi module, a message of ESP-IDF and a log written at the same
  time may mix on the port; and of two tasks that log at the same time,
  one line may be dropped, as the driver takes its lock with no wait.
- On the laptop, a standard output that is a pipe nobody empties holds the
  caller once it is full.
- The log file of the ground grows with no limit: each start of the
  `backend` makes a new one.
- On a board, each line held for the ground takes a slot of the reliable
  delivery, 216 bytes. On the flight controller board, the 64 slots take
  RAM the flight software will want
  ([the memory of datalink](datalink.md#the-memory)): the count is
  revisited with the rate of its logs.
- The slots keep the oldest lines and refuse the new ones: while no `backend`
  is heard, lines that repeat keep out the ones that matter. Two do so on the
  flight controller board. In a cut, once the rates of
  [telemetry](telemetry.md#the-thread-and-its-pass) are applied, its warning of
  the samples lost, one a second, fills the 64 slots about 66 s after its
  start. For a sensor unplugged, the debug line of each failed retry of
  [imu](imu.md#the-logs) or [baro](baro.md#the-logs), 10 a second, fills them in
  about 6 s. These times are calculated from the periods, not measured. A loss
  of `imu` or of `rc` later in the cut then reaches RTT only, and the ground
  reads the count of the lines lost. TBD: how it is avoided; blocked by the
  owner's choice.
- On the flight controller board, the 64 slots are in `.data`, not
  `.bss`, as a stream of the reliable delivery starts two counters at 1:
  they take 13.9 KB of flash more, and are copied to RAM at each reset.
- `GroundLogSink::write()` takes the lock of `datalink` to copy a line: a
  task of high priority that logs may wait for the task of `datalink`
  while it holds it.
- An added sink must outlive `DiagManager`, as `addSink()` says, yet
  `GroundLogSink` needs `datalink`, made after `diag`, and is destroyed
  before `diag`: no log may come once `datalink` is stopped. TBD: a sink
  that can be removed, or the note of `addSink()` relaxed; blocked by the
  owner's choice.
- `LogReceiver` takes every line, even one whose write to the file fails:
  that line is acknowledged, and lost.
- A line taken by a `backend` that stops before its acknowledgement goes is
  written again by the next one: it is then in both files.

## Debt

- The line of a log is built on the stack of its caller, at the cost given
  in [Risks](#risks). It moves off the stack, to a static pool of lines,
  when the RAM of a board gets tight.
