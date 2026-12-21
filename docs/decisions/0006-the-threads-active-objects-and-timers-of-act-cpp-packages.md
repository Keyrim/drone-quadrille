# ADR-0006: The threads, active objects and timers of ACT-Cpp-Packages <!-- omit from toc -->

Read by: anyone who adds a thread, a countdown or a periodic call to a
component, or who changes how a node keeps its time.
Changed: never once accepted; a new ADR supersedes it.

Status: proposed
Date: 2026-12-20

## Table of contents <!-- omit from toc -->

- [Context](#context)
- [Options considered](#options-considered)
  - [The port of the Wi-Fi module](#the-port-of-the-wi-fi-module)
  - [The two clocks](#the-two-clocks)
  - [The time of the board](#the-time-of-the-board)
  - [The model of datalink](#the-model-of-datalink)
- [Decision](#decision)
  - [Decided by the owner](#decided-by-the-owner)
  - [Calls made without the owner](#calls-made-without-the-owner)
- [Consequences](#consequences)

## Context

`cpp/` had bricks of its own for what an OS gives: a thread woken by a
notification for each of `imu`, `baro` and `datalink`, two clocks with
their countdowns and periodic calls, one clock driver per node, and the
guard of the I2C bus. ACT-Cpp-Packages now has the same bricks, on Linux,
FreeRTOS and ESP-IDF: `act_os` (threads, mutexes, critical sections),
`act_ao` (active objects) and `act_timer` (timer managers and timers). They
take the API of the bricks of another project of All Circuits
Technologies. Less code of our own to keep, and the base of the other
projects of the company.

While this step was made, `main` gave the tasks of `imu`, `baro`, of the
UART link of `datalink`, `Usart1Link`, and of `rc`, new, a library of
their own, `worker`, a task woken by an interrupt, and `time` a
`takeCountdown()` for the ends of their countdowns. The step takes them
in.

What the library imposes:

- It is not released: its branch `integration/all-bricks` is not merged
  into `master`, and was rewritten once. The submodule is pinned to a
  commit.
- One port of `act_os` per build, set before the library is added.
- The `TimerManager` of the library runs on the tick of the OS: a call is
  late by a tick or more, which suits delays of 10 ms and more. A delay
  of `act_timer` is 1 ms at least.
- No post, no notification and no start or stop of a timer while a
  critical section is held, nor a start or stop of a timer in an
  interrupt.

What `cpp/` needs: `imu` and `baro` date each sample, `imu` in the
interrupt of its data ready at 1 kHz, to the microsecond
([imu](../architecture/components/imu.md)); and the code on a board
allocates nothing once started
([CPP-7](../../rules/coding-rules/cpp.md#cpp-7-no-dynamic-allocation-on-a-board-once-started)).

## Options considered

### The port of the Wi-Fi module

`act_os` had a port for Linux and one for the FreeRTOS of the kernel; the
FreeRTOS of ESP-IDF differs: a critical section takes a spinlock, and the
kernel has no target `freertos_kernel`.

- **A port of our own, in this repository.** Pro: fast. Con: ours to keep.
- **A port in the library.** Pro: of use to the other projects. Con: it
  depends on the library.
- **Our code kept on the module.** Pro: nothing to write. Con: two ways to
  do the same thing, and the interfaces of the drivers stay.

### The two clocks

`act_timer` knows one clock, `act::os::Clock`; `cpp/` has two
([concepts](../architecture/concepts.md#time)).

- **A thin typed layer in `time`.** Pro: the two managers behind a timer
  per clock; mixing the clocks does not compile. Con: some code of our own.
- **`act_timer` as it is.** Pro: the least code of our own. Con: the
  manager of one clock passed for the other compiles.

### The time of the board

On the board, `imu` needs a time to the microsecond, read in an interrupt,
on the clock of its timers.

- **The `TimerManager` of the library, on the tick of FreeRTOS.** Pro: no
  code of our own. Con: the time moves by 1 ms, so two samples at 1 kHz can
  get the same time.
- **The `ManualTimerManager` of the library, ticked at 1 kHz by a hardware
  timer.** Pro: close to the simulation. Con: its `now()` takes a mutex,
  which an interrupt cannot take; its time moves at each tick only, so the
  samples are dated to the millisecond again; a task wakes every
  millisecond, with or without a deadline.
- **A manager of our own, on the interface of `act_timer`, on TIM5.** Pro:
  its time is read on TIM5 to the microsecond, from an interrupt too; a
  compare of TIM5 wakes its thread at the next deadline only. Con: code of
  our own, specific to the board.

### The model of datalink

`datalink` answers at once to the threads that call it (`send()`,
`counters()`, `typeOf()`), and guards its state with a lock.

- **A: the lock kept, in an `act::os::Mutex`, and an active object for the
  work of its thread.** Pro: those that use `datalink` do not change. Con:
  the lock stays.
- **B: everything through messages.** Pro: no lock. Con: a call posts and
  its answer comes later, so `datalink` and those that call it are
  redesigned; the other project never makes a caller wait for a message to know
  if its call is taken.
- **C: the model of the other project.** The state belongs to the handler alone;
  `send()` decides at once from atomics and a slot reserved by
  compare-and-swap; the reads read a copy the handler publishes; no lock.
  Pro: no lock, the callers do not change. Con: `datalink` is redesigned.

## Decision

`cpp/` replaces its bricks with `act_os`, `act_ao` and `act_timer`, and
keeps of its own only the time of the board, as
[decided by the owner](#decided-by-the-owner), with the
[calls made without the owner](#calls-made-without-the-owner).

### Decided by the owner

- The Wi-Fi module uses the port of the library, `act_os_espidf`, not a
  port of our own.
- `act_timer` as it is, with no typed layer of our own: the risk of taking
  the wrong manager is accepted.
- Two timer managers where the times differ, in simulation: the
  `ManualTimerManager` for the logical clock, so that it follows Gazebo,
  paused or accelerated, and the `TimerManager` for the system clock, so
  that `datalink` keeps its real pace. Where both clocks are real time, one
  manager is given for both. The managers of each program are in
  [time](../architecture/components/time.md#the-managers-of-each-program).
- On the board, a manager of our own on TIM5, `Tim5TimerManager`, for the
  system and the logical clock, rather than the tick of FreeRTOS at 1 ms.
- `datalink`: A in this step, then C, in its own step, with its own design.
  B is not followed.
- The patterns of the other project: messages as a `std::variant`, the capacity of
  each queue computed and checked by a `static_assert`, an interrupt that
  posts a wake-up guarded by a flag, a callback of a timer that posts its
  `StartId`.
- `worker` is replaced by the bricks of the library: `Usart1Link`, over
  the port of [uart](../architecture/components/uart.md), reads its UART in
  the thread of `datalink`, and `rc` runs on an active object, its timeout
  on `act_timer`, its interrupt posting a wake-up guarded by a flag, as
  `imu`.
- The submodule is pinned to the commit of the move. If that commit is gone
  once the branch is merged, it takes `master` of the library.

### Calls made without the owner

The owner reviews these.

- `CONFIG_FREERTOS_HZ=1000` on the module: at the 100 Hz of ESP-IDF, a call
  of `datalink` could be 20 ms late, and it ticks every 10 ms.
- The tick of the board stays at 1000 Hz, though no timer of the board
  rests on it any more.
- `time::Clocks`, two named references, so that a use names its clock; a
  component with a thread is given an `act::ao::AbsActiveObject<TMsg> &`.
- `wifi` gets no active object: its callbacks come from one task already.
- The receive tasks of the links on Linux and on the Wi-Fi module are
  unchanged. `Usart1Link` has none: its interrupt wakes the thread of
  `datalink`, which, at each turn, has each link give what it received,
  `AbsLink::receivePending()`, its lock released
  ([datalink](../architecture/components/datalink.md#the-thread-and-the-lock)).
  The object of `datalink` keeps its priority, below the thread of the
  timers.
- `rc` takes the priority and the stack that its task had on `main`, those
  of `baro`, 4 KB; the call of its timer takes the frames that came first,
  as its countdown did.
- The guard of `i2c` is replaced by an `act::os::CriticalSection` only
  under two conditions: a section is never taken twice, one inside the
  other, and nothing posts, notifies or touches a timer while it is held.
- The program owns, starts and stops each active object, and gives its
  name, priority and stack
  ([CPP-10](../../rules/coding-rules/cpp.md#cpp-10-no-preprocessor-condition-on-a-node-or-a-variant));
  on Linux, the `try` around a start that can throw is in the program.
- The time of a data ready stays in its latch: the latest one wins, as
  before.
- A board check of the timers kept on each node.
- One compare channel of TIM5 for the manager of the board, where the two
  clocks used two.
- `cpp/app/sandbox`, local and not committed, is left as it is.
- This ADR, for a choice that touches several components.

## Consequences

- The drivers of `imu`, `baro` and `datalink`, `worker`, the old clocks,
  countdowns and periodic calls, `takeCountdown()`, and the guard of the
  I2C bus are gone: less code of our own. What stays of `time` is the
  display time, `time::Clocks` and the manager of the board.
- Each node sets its port in its own file: `ACT_OS_PORT` is `act_os_std` on
  `linux`, `act_os_freertos` on `stm32f405`, `act_os_espidf` on `esp32c3`.
  The FreeRTOS of the board and the ESP-IDF of the module are set as the
  library needs, in
  [FreeRTOSConfig.h](../../cpp/node/stm32f405/freertos/FreeRTOSConfig.h) and
  [sdkconfig.defaults](../../cpp/node/esp32c3/sdkconfig.defaults). The last
  notification of each task is the library's: no code of `cpp/` uses it.
- On the board, the two clocks and their drivers give way to the one
  manager of [time](../architecture/components/time.md#the-manager-of-the-board).
- The library moves under us until it reaches `master`.
- `Tim5TimerManager` is code of our own on the protected part of
  `AbsTimerManager`: a change of that part in the library breaks it, and
  only its board check runs it
  ([time](../architecture/components/time.md#risks)).
- `ManualTimerManager` is a tool of the tests of the library; it runs in
  `flight-controller sim` here. Its authors are told, so that it keeps what
  `sim` needs.
- The manager of one clock passed for the other compiles
  ([time](../architecture/components/time.md#risks)).
- `act_os_espidf` is built through `idf_build_process()`, which the library
  does not check.
- `datalink` keeps its lock until the model C
  ([datalink](../architecture/components/datalink.md#the-thread-and-the-lock)).
- The bench ran on commit `03ec876`:
  - the board check of the timers, on the board and on the module, every
    value in range;
  - `imu-board-check` and `baro-board-check`, on the board;
  - the checks of `datalink`, on the board and on the module, and the speed
    test of the UART link, passing;
  - the whole chain, the board, `gateway` on the Wi-Fi and `backend`, for
    4 minutes, with no node lost;
  - the simulation on Gazebo, paused, then run at about 4 times real time.

  The figures are in [datalink](../architecture/components/datalink.md#variants),
  for the stacks and the memory, in [wifi](../architecture/components/wifi.md#risks),
  for the stack of a join, and in [tests](../process/tests.md#manual-tests),
  for the bench of `imu` and `baro`. The stacks of the thread of the timers
  were measured on the commit `9c87894`, which also holds the rejoin in
  that thread. Not run: the rejoin of the Wi-Fi module once its
  network drops, left to the bench of the owner.
- On the bench of the merge of `main`, the UART link read in the thread of
  `datalink` ran its speed test and the check of `datalink` on the board:
  the stacks are in
  [datalink](../architecture/components/datalink.md#variants).
  `rc-board-check` ran with its receiver on 2026-12-21: `rc` on its active
  object and its loss on `act_timer` give what its task gave, in
  [tests](../process/tests.md#manual-tests).
