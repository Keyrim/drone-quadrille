# time <!-- omit from toc -->

Read by: anyone who uses the time in a component, or who ports `time` to a
node.
Changed: when the realisation of `time` changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
- [Variants](#variants)
  - [The managers of each program](#the-managers-of-each-program)
  - [The clock drivers](#the-clock-drivers)
- [Inside](#inside)
  - [The manager of the board](#the-manager-of-the-board)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)

## Code

[`cpp/lib/time`](../../../cpp/lib/time).

A component is given the timer managers of
[act_timer](../../../libs/ACT-Cpp-Packages/lib/act_timer/README.md), one per
clock, as `time::Clocks`
([clocks.hpp](../../../cpp/lib/time/include/time/types/clocks.hpp)): two
references, `system` and `logical`, so that each use names its clock
([concepts](../concepts.md#time)). Its countdowns and periodic calls are
`act::timer::Timer` objects of the manager of their clock, and it reads the
time from that manager, `clocks.logical.now()` for instance, never from
`act::os::Clock::now()`: on the board, the time of the manager is the one of
TIM5, whose zero is not the one of `act::os::Clock`.

## Variants

### The managers of each program

Only the program knows what is behind each reference of `time::Clocks`:

| Program                   | System clock                                  | Logical clock                             |
| ------------------------- | --------------------------------------------- | ----------------------------------------- |
| `flight-controller board` | `Tim5TimerManager`, on TIM5                   | The same one                              |
| `gateway`                 | The `TimerManager` of `act_timer`, on ESP-IDF | The same one                              |
| `backend`, Linux checks   | The `TimerManager` of `act_timer`             | The same one                              |
| `flight-controller sim`   | The `TimerManager` of `act_timer`             | The `ManualTimerManager` of [sim](sim.md) |

Where both clocks are real time, one manager is given for both. In
simulation, the system clock stays real time while Gazebo is paused or
accelerated: what runs on it keeps its real pace.

The board check of the timers of each node runs the manager of its node:
`time-board-check` on the flight controller board, whose
[check.gdb](../../../cpp/lib/time/tests/stm32f405/check.gdb) says what it
expects, and the check of time in `esp32c3-board-check` on the Wi-Fi module.

### The clock drivers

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
compare channel and its own task.

On the Wi-Fi module, esp_timer is the time of both clocks, in 64-bit
microseconds; each clock has its own one-shot esp_timer and its own task.

### The manager of the board

`Tim5TimerManager`
([tim5_timer_manager.hpp](../../../cpp/lib/time/include/time/stm32f405/tim5_timer_manager.hpp))
is the timer manager of the flight controller board. The list of the timers
and the rules of their calls are those of `act_timer`, in `AbsTimerManager`;
the manager gives their time and the thread of their calls:

- Its time is the one of `Tim5Counter`: TIM5, extended to 64 bits, read
  from a task or from an interrupt. Its precision, given to
  `AbsTimerManager`, is 1 µs.
- Its thread waits for a wake-up, makes a pass, then arms channel 3 of TIM5
  at the next deadline. A deadline already passed once the channel is
  armed gives another pass at once: the channel would only match it a turn
  of the counter later, 71 minutes.
- The match of the channel wakes the thread, from the interrupt of TIM5; so
  does a start that makes its timer the first one.
- With no timer running, the channel is not armed again: it still matches
  once per turn of the counter, and that pass finds nothing. A deadline
  more than 71 minutes ahead matches early the same way, and the pass arms
  it again.

So no timer of the board waits on the tick of FreeRTOS. The thread has the
highest priority of the program: the calls only post to their owners. The
manager is static, made at start-up and never destroyed; the program gives
it the name, the priority and the stack of its thread, and starts it before
the scheduler.

## Rules not followed

- [CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected):
  `time` logs nothing, as no component that the logs depend on: a log
  carries the time, so `time` logging would be a cycle. Its failures are
  returned, and logged by its caller.
- [ADR-0002](../../decisions/0002-freertos-on-the-flight-controller.md):
  `time` is a low layer, yet has a context of its own per clock, and the
  manager of the board a thread of its own. A deadline has no caller to run
  in; an interrupt cannot take the lock of the list; and calls made in an
  interrupt would not be the code that runs on Linux
  ([QG-2](../../specs/context.md#quality-goals)).

## Risks

- A countdown or a periodic call stopped from another thread may still
  call once, when its call had already started. The method called only
  posts to its owner, which then ignores an event that came too late.
- On the laptop, a countdown or a periodic call cannot be destroyed while
  its call may run: `stop()` does not wait for it. The owners on a board
  live as long as the program.
- The manager of one clock passed for the other compiles: `time::Clocks`
  names the clocks, but its two references have the same type.
- The manager of the board is code of our own, on the protected part of
  `AbsTimerManager`: a change of that part in `act_timer` breaks it, and
  only its board check runs it.
