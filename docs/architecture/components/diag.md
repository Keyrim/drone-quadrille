# diag <!-- omit from toc -->

Read by: anyone who logs from a component, or who ports `diag` to a node.
Changed: when the realisation of `diag` changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
- [Variants](#variants)
- [Inside](#inside)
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

A log is a `LogStream`, on the stack of its caller: both times, the
level, the path and the text, in a buffer of `LINE_SIZE` bytes, written to
the sink in one call at the end of the statement. Below the minimum level
compiled, `QUADRILLE_LOG_MIN_LEVEL` of
[default.cmake](../../../cpp/config/default.cmake), a logger returns a
`NullLogStream`, which the compiler removes with its text.

## Rules not followed

- [CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected):
  a sink that fails to start cannot log it: `DiagManager::init()` returns
  the failure, and the program stops.

## Risks

- An argument that calls a function is evaluated even when its log is
  stripped at compile time.
- The line of a log is on the stack of its caller: a function that holds a
  compiled log reserves about 190 bytes while it runs, whether its log
  runs or not, and a log that runs adds about 0.5 KB below it, on the
  flight controller board. The stack of a task grows with the functions
  that log on its deepest path, and with the minimum level compiled.
- The loggers are made at start-up, in one thread: their list is not
  guarded, and a logger made while another thread logs or looks for one is
  not supported.
- On the Wi-Fi module, a message of ESP-IDF and a log written at the same
  time may mix on the port; and of two tasks that log at the same time,
  one line may be dropped, as the driver takes its lock with no wait.
- On the laptop, a standard output that is a pipe nobody empties holds the
  caller once it is full.

## Debt

- The software of the laptop writes its logs to its console only, not to
  the file that [concepts](../concepts.md#logs) asks for. The file comes
  with the first need to keep the logs of the ground.
- The line of a log is built on the stack of its caller, at the cost given
  in [Risks](#risks). It moves off the stack, to a static pool of lines,
  when the RAM of a board gets tight.
