# time <!-- omit from toc -->

Read by: anyone who uses the time in a component, or who ports `time` to a
node.
Changed: when the realisation of `time` changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
- [Variants](#variants)
- [Inside](#inside)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)

## Code

[`cpp/lib/time`](../../../cpp/lib/time).

## Variants

One clock driver per node, behind `AbsClockDriver`, each in its own
target, which the program links:

| Driver                | Target                     | Clocks                                               |
| --------------------- | -------------------------- | ---------------------------------------------------- |
| `SteadyClockDriver`   | `quadrille-time-linux`     | Both, on the laptop; the system clock in simulation. |
| `FreeRtosClockDriver` | `quadrille-time-stm32f405` | Both, on the flight controller board.                |
| `EspTimerClockDriver` | `quadrille-time-esp32c3`   | Both, on the Wi-Fi module.                           |

## Inside

Each clock has a `ClockService`, the same on every node: the calls armed on
it, kept in the order of their deadlines, in a list whose elements are the
`Timeout` and `Timer` objects themselves, so nothing is allocated. Its
driver gives the time, guards the list, and wakes it up at the next
deadline, in a context of its own: a thread on Linux, a task on FreeRTOS.
The calls are made there, with the list released, so a call may start or
stop any countdown, its own included.

On the board, TIM5, a 32-bit timer at 1 MHz, is the time of both clocks,
extended to 64 bits by counting its overflows; each clock has its own
compare channel and its own task. Its 1 MHz is divided from the clock of the
timers of APB1, read by [chip](chip.md).

On the Wi-Fi module, esp_timer is the time of both clocks, in 64-bit
microseconds; each clock has its own one-shot esp_timer and its own task.

## Rules not followed

- [CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected):
  `time` logs nothing, as no component that the logs depend on: a log
  carries the time, so `time` logging would be a cycle. Its failures are
  returned, and logged by its caller.
- [ADR-0002](../../decisions/0002-freertos-on-the-flight-controller.md):
  `time` is a low layer, yet has a context of its own per clock. A
  deadline has no caller to run in; an interrupt cannot take the lock of
  the list; and calls made in an interrupt would not be the code that runs
  on Linux ([QG-2](../../specs/context.md#quality-goals)).

## Risks

- A countdown or a periodic call stopped, or started again, from another
  thread may still call once, when its call had already started. The
  method called only posts to its owner, which then ignores an event that
  came too late. For a countdown whose method sets a flag and wakes the
  task of its owner, the task takes the flag with `takeCountdown()`
  ([timeout.hpp](../../../cpp/lib/time/include/time/services/timeout.hpp)),
  beside `Timeout`, the one rule for it: the flag set, and the countdown not
  running again. A flag set while the countdown runs again is from a start
  before, and is ignored.
- On the laptop, a countdown or a periodic call cannot be destroyed while
  its call may run: `stop()` does not wait for it. The owners on a board
  live as long as the program.
