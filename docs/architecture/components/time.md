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
| `GazeboClockDriver`   | `quadrille-sim`            | The logical clock in simulation ([sim](sim.md)).     |

## Inside

Each clock has a `ClockService`, the same on every node: the calls armed on
it, kept in the order of their deadlines, in a list whose nodes are the
`Timeout` and `Timer` objects themselves, so nothing is allocated. Its
driver gives the time, guards the list, and wakes it up at the next
deadline, in a context of its own: a thread on Linux, a task on FreeRTOS.
The calls are made there, with the list released, so a call may start or
stop any countdown, its own included.

On the board, TIM5, a 32-bit timer at 1 MHz, is the time of both clocks,
extended to 64 bits by counting its overflows; each clock has its own
compare channel and its own task.

On the Wi-Fi module, esp_timer is the time of both clocks, in 64-bit
microseconds; each clock has its own one-shot esp_timer and its own task.

## Rules not followed

- [CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected):
  `time` logs nothing, as no component that the logs depend on: a log
  carries the time, so `time` logging would be a cycle. Its failures are
  returned, and logged by its caller.
- [CPP-3](../../../rules/coding-rules/cpp.md#cpp-3-clean-for-clang-tidy):
  the code of the board has two checks off, which the `.clang-tidy` of
  its folders names with why.

## Risks

- A countdown or a periodic call stopped from another thread may still
  call once, when its call had already started. The method called only
  posts to its owner, which then ignores an event that came too late.
