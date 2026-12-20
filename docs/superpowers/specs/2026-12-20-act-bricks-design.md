# Design: the threads, active objects and timers of ACT-Cpp-Packages <!-- omit from toc -->

Read by: whoever plans or builds the move of `cpp/` to `act_os`, `act_ao`
and `act_timer`, and the owner who approves it.
Changed: while this step is designed, after the owner's approval. A work
document: the lasting design goes to the docs of
[Docs to update](#docs-to-update).

## Table of contents <!-- omit from toc -->

- [Intent](#intent)
- [Goals, non-goals, anti-goals](#goals-non-goals-anti-goals)
- [Constraints](#constraints)
- [Approaches](#approaches)
  - [The port of the Wi-Fi module](#the-port-of-the-wi-fi-module)
  - [The two clocks](#the-two-clocks)
  - [The time of the board](#the-time-of-the-board)
  - [The model of datalink](#the-model-of-datalink)
- [The libraries and their ports](#the-libraries-and-their-ports)
- [The time](#the-time)
  - [The managers of each program](#the-managers-of-each-program)
  - [The manager of the board](#the-manager-of-the-board)
  - [The simulated time](#the-simulated-time)
  - [What is left of time](#what-is-left-of-time)
  - [A call after a stop](#a-call-after-a-stop)
- [imu and baro: active objects](#imu-and-baro-active-objects)
- [datalink: the lock and a wake-up](#datalink-the-lock-and-a-wake-up)
- [wifi](#wifi)
- [i2c](#i2c)
- [The programs](#the-programs)
- [Tests](#tests)
- [Risks](#risks)
- [Docs to update](#docs-to-update)
- [Left to the builder](#left-to-the-builder)
- [Calls made without the owner](#calls-made-without-the-owner)

## Intent

`cpp/` has bricks of its own for what an OS gives: a task woken by a
notification for each component (the drivers of `imu`, `baro` and
`datalink`), two clocks with their countdowns and periodic calls, one
driver per node (`time`), and the guard of the I2C bus. ACT-Cpp-Packages
now has the same bricks, on Linux, FreeRTOS and ESP-IDF: `act_os`,
`act_ao` and `act_timer`, on its branch `integration/all-bricks`. They
take the API of the bricks of needleless, another project of All Circuits
Technologies (`ndl::ao`, `ndl::timer`).

What the owner wants: replace the bricks of `cpp/` with those of the
library. Read by the assistant, not corrected by the owner: less code of
our own to keep, and the base of the other projects of the company.

What the owner decided:

1. The Wi-Fi module uses the ESP-IDF port of the library,
   `act_os_espidf`, not a port of our own.
2. `act_timer` is used as it is: a component is given an
   `act::timer::AbsTimerManager &` for each clock it uses, and its timers
   are `act::timer::Timer`. No wrapper of our own makes the two clocks two
   types: passing the manager of one clock for the other compiles. The
   owner accepts the risk: take the right instance.
3. Each component is given two timer managers, one for the system clock
   and one for the logical clock; the program decides what is behind
   them. In simulation, two managers: the `TimerManager` of the library,
   in real time, for the system clock, so that `datalink` keeps its real
   pace, and the `ManualTimerManager` of the library, which `sim` moves on
   to the time of Gazebo, for the logical clock. Where both clocks are
   real time, one manager is given for both.
4. On the flight controller board, the timers do not run on the tick of
   FreeRTOS. The board has a timer manager of our own, on the interface of
   `act_timer`: it reads its time on TIM5, to the microsecond, and a
   compare of TIM5 wakes it at the next deadline only. It is given for both
   clocks ([The manager of the board](#the-manager-of-the-board)).
5. `datalink` goes in two steps: this one keeps its lock, an
   `act::os::Mutex`, and makes its thread an active object that only
   receives a wake-up (A). The model of needleless, where the state
   belongs to the handler alone and the immediate answers come from
   atomics, with no lock (C), comes later, with its own design and branch.
6. The patterns of needleless are followed: the messages are a
   `std::variant`; the capacity of each queue is computed and checked by
   a `static_assert`; an interrupt posts a wake-up guarded by a flag, so
   that one at most waits; the callback of a timer posts its `StartId`,
   and the handler checks `isCurrent()`; the timers are the last members
   of their class.
7. The submodule is pinned to `4b5e285`. If that commit is gone once the
   branch is merged, the submodule takes `master` of the library.

## Goals, non-goals, anti-goals

Goals:

- No code of our own left for a task woken by a notification, a
  countdown, a periodic call, or a lock that `act_os` gives. Of the
  clocks, only what the library cannot give stays ours: the time of the
  board, on TIM5.
- The behaviour seen today kept: what `imu-board-check`,
  `baro-board-check`, the checks of `datalink`, the `gateway` and the
  simulation show on the bench.
- The two TBDs of [technology](../../architecture/technology.md) on
  concurrency and on the libraries of a board answered.

Non-goals:

- `act_logger` and `act_stream`: not asked.
  [ADR-0004](../../decisions/0004-the-logger-of-cpp.md) stands.
- The model C of `datalink`: a later step.
- The receive tasks and threads of the links of `datalink` (`Usart1Link`,
  `EspUartLink`, `EspUdpLink`, `UdpLink`): they stay as they are.
  2026-12-20: the merge of `main` moved the read of USART1 into the thread
  of `datalink`, and `Usart1Link` has no receive task since
  ([ADR-0006](../../decisions/0006-the-threads-active-objects-and-timers-of-act-cpp-packages.md)).
- `cpp/app/sandbox`: a local prototype, excluded from git and not added
  by `cpp/CMakeLists.txt`. It is not touched, and no longer builds once
  `AbsClockDriver` goes.

Anti-goals:

- A regression on the bench: a sensor read less often, a link that drops
  more, a task whose stack overflows.
- An allocation on a board once started
  ([CPP-7](../../../rules/coding-rules/cpp.md#cpp-7-no-dynamic-allocation-on-a-board-once-started)).
- A copy of the code of the library in this repository.

## Constraints

- **The library is not released.** `integration/all-bricks` is not merged
  into `master`, and was rewritten once, on 2026-12-18.
- **What `cpp/` uses of `act_foundation` is still there** on that commit:
  `AbsManager`, `AbsService`, `LogsLevel`, whose strings became
  `std::string_view`.
- **One port of `act_os` per build**, set by `ACT_OS_PORT` before the
  library is added: `act_os_std` on `linux`, `act_os_freertos` on
  `stm32f405`, `act_os_espidf` on `esp32c3`. `act_os_freertos` needs the
  target `freertos_kernel`, which
  [the node of the board](../../../cpp/node/stm32f405/node.cmake) has.
  `act_os_espidf` needs `idf::freertos` and `idf::esp_timer`, which
  `idf_build_process()` of
  [the node of the module](../../../cpp/node/esp32c3/node.cmake) makes;
  the library only checks it in a project of `idf.py`, so it is the
  first thing to build.
- **The FreeRTOS of the board** needs, in
  [FreeRTOSConfig.h](../../../cpp/node/stm32f405/freertos/FreeRTOSConfig.h):
  `configUSE_RECURSIVE_MUTEXES` 1 (0 today),
  `configTASK_NOTIFICATION_ARRAY_ENTRIES` 2, and the `INCLUDE_` options
  the [README of act_os](../../../libs/ACT-Cpp-Packages/lib/act_os/README.md#freertos)
  lists. The last notification of each task is the library's: no code of
  `cpp/` uses it.
- **The ESP-IDF of the module** needs, in
  [sdkconfig.defaults](../../../cpp/node/esp32c3/sdkconfig.defaults):
  `CONFIG_FREERTOS_TASK_NOTIFICATION_ARRAY_ENTRIES=2`, and
  `CONFIG_FREERTOS_HZ=1000`, see
  [Calls made without the owner](#calls-made-without-the-owner).
- **The `TimerManager` of the library runs on the tick.** It waits in
  ticks, and a call is late by `act::os::Clock::PRECISION` at most, plus a
  tick. Under FreeRTOS, `act::os::Clock::now()` counts the ticks too: it
  moves by 1 ms at 1000 Hz. Under ESP-IDF it reads esp_timer, to the
  microsecond; on Linux, the steady clock. It suits delays of 10 ms and
  more, not the time of a sample.
- **What needs the microsecond is on the logical clock.** `imu` and
  `baro` read the time of each sample on it, `imu` in the interrupt of its
  data ready, at 1 kHz; their watchdog and the period of `baro` run on it.
  The system clock holds the rest: the step deadlines of `imu` and `baro`
  (5 ms, the shortest delay armed today), their retries, `datalink` (a
  tick every 10 ms) and `wifi` (1 s).
- **A delay of `act_timer` is 1 ms at least**, and 100 years at most.
- **The rules of the library on a microcontroller**: a message is small
  and holds no resource; no post, no notification, no start nor stop of a
  timer while an `act::os::CriticalSection` is held, nor a start or stop
  of a timer in an interrupt; a static active object is started last in
  `main`, before the scheduler, which leaves the interrupts masked until
  then.
- **The rules of `cpp/`**:
  [CPP-10](../../../rules/coding-rules/cpp.md#cpp-10-no-preprocessor-condition-on-a-node-or-a-variant)
  (what differs per node is in the files of its target: the priority and
  the stack of a thread are given by the program),
  [CPP-14](../../../rules/coding-rules/cpp.md#cpp-14-a-dependency-is-injected-by-reference)
  (a component is given its active object and its managers),
  [CPP-21](../../../rules/coding-rules/cpp.md#cpp-21-a-program-starts-its-managers-in-order),
  [CPP-22](../../../rules/coding-rules/cpp.md#cpp-22-the-logical-time-is-never-compared-by-hand),
  which names the timers of `time` and is reworded.

## Approaches

### The port of the Wi-Fi module

`act_os` had a port for Linux and one for the FreeRTOS of the kernel, and
the FreeRTOS of ESP-IDF differs: a critical section takes a spinlock, and
the kernel has no target `freertos_kernel`.

- **A port of our own, in this repository.** The README of `act_os`
  allows it. Fast, but ours to keep.
- **A port in the library.** Of use to the other projects.
- **Our code kept on the module.** Nothing to write, but two ways to do
  the same thing, and the interfaces of the drivers stay.

Taken: the port in the library, which Dorian Benech wrote on 2026-12-18
(`act_os_espidf`), checked on two ESP32 in QEMU and built for the
ESP32-C3.

### The two clocks

`act_timer` knows one clock, `act::os::Clock`; `cpp/` has two
([concepts](../../architecture/concepts.md#time)).

- **A: a thin typed layer in `time`.** The two managers behind a timer
  per clock: mixing the clocks does not compile, as today. Some code of
  our own.
- **B: `act_timer` as it is.** Each component is given the managers. The
  least code of our own; a manager passed for the other compiles.

Taken by the owner: B.

### The time of the board

On the board, `imu` needs a time to the microsecond, read in an
interrupt, on the clock of its timers.

- **The `TimerManager` of the library, on the tick of FreeRTOS.** No code
  of our own; the time moves by 1 ms, so two samples at 1 kHz can get the
  same time, and the timers of the board rest on a tick of 1 ms.
- **The `ManualTimerManager` of the library, ticked at 1 kHz by a
  hardware timer.** Close to the simulation, where Gazebo ticks it. But
  its `now()` takes a mutex, which an interrupt cannot take; its time
  moves only at each tick, so the samples are dated to the millisecond
  again; and a task wakes every millisecond, with or without a deadline.
- **A manager of our own, on the interface of `act_timer`.** Its time is
  read on TIM5, to the microsecond, from an interrupt too; a compare of
  TIM5 wakes its task at the next deadline only. Some code of our own,
  specific to the board.

Taken by the owner: the manager of our own. `AbsTimerManager` is made for
it: the library writes that an implementation gives the time and the
thread of the passes.

### The model of datalink

`datalink` answers at once to the threads that call it (`send()`,
`counters()`, `typeOf()`), and guards its state with a lock.

- **A: the lock kept**, an `act::os::Mutex`, and an active object for
  the work of its thread. Those that use `datalink` do not change.
- **B: everything through messages**: a call posts, and its answer comes
  back later. `datalink` and those that call it are redesigned.
- **C: the model of needleless**: the state belongs to the handler alone;
  `send()` decides at once from atomics and a slot reserved by
  compare-and-swap; the reads read a copy the handler publishes; the
  watches and the services are linked before the start; no lock.
  `datalink` is redesigned, those that call it are not.

Taken by the owner: A in this step, then C in its own step. needleless
never makes a caller wait for a message to know if its call is taken, so
B is not followed.

## The libraries and their ports

- The submodule `libs/ACT-Cpp-Packages` is moved to `4b5e285`.
- [cpp/CMakeLists.txt](../../../cpp/CMakeLists.txt) adds `act_os`,
  `act_ao` and `act_timer` after `act_foundation`, each built with its
  own flags as `act_foundation` is.
- The node sets `ACT_OS_PORT` in its own file, before the libraries are
  added: no condition on the node in the shared files
  ([CPP-10](../../../rules/coding-rules/cpp.md#cpp-10-no-preprocessor-condition-on-a-node-or-a-variant)).
- The settings of FreeRTOS and ESP-IDF of [Constraints](#constraints).

## The time

### The managers of each program

| Program                   | System clock                                  | Logical clock                     |
| ------------------------- | --------------------------------------------- | --------------------------------- |
| `flight-controller board` | The manager of the board, on TIM5             | The same one                      |
| `gateway`                 | The `TimerManager` of the library, on ESP-IDF | The same one                      |
| `backend`, Linux checks   | The `TimerManager` of the library             | The same one                      |
| `flight-controller sim`   | The `TimerManager` of the library             | The `ManualTimerManager` of `sim` |

Where both clocks are real time, one manager is given for both: on the
board, one task and one stack less than today. In simulation, the system
clock stays real time while Gazebo is paused or accelerated: `datalink`,
`wifi` and the step deadlines keep their real pace.

A component is given its managers by reference, as `time::Clocks`, a
structure of two references named `system` and `logical`. A use reads
`clocks.logical`: it names its clock, as
[concepts](../../architecture/concepts.md#time) asks. Only the program
knows what is behind each reference.

A component reads the time from its manager, never from
`act::os::Clock::now()`: on the board, the time of the manager is the
time of TIM5, whose zero is not the one of `act::os::Clock`.

### The manager of the board

A class of `time`, in the files of the target of the board
(`time/stm32f405/`), that implements `act::timer::AbsTimerManager`:

- **Its time** is the one of `Tim5Counter`, kept from today: TIM5 at
  1 MHz, extended to 64 bits by counting its overflows. It is read from
  a task or from an interrupt. Its precision, given to `AbsTimerManager`,
  is 1 µs.
- **Its passes** are made by an `act::os::Thread` with an
  `act::os::Notification`, at the priority of the tasks of the clocks
  today, the highest of the program. Its loop waits for the notification,
  makes a pass (`runDue()`), then arms a compare channel of TIM5 at
  `nextDeadline()`, or disarms it when no timer runs. A deadline already
  passed once the channel is armed gives another pass at once.
- **The compare interrupt** of TIM5 notifies the task.
- **`wake()`**, called when a start makes a timer the first one, notifies
  the task, which arms the channel again.
- **`isPassThread()`** is `isCurrent()` of its thread.
- Static, made at start-up, never destroyed.

So the interrupt of the data ready reads `clocks.logical.now()`: the time
of TIM5, to the microsecond, on the clock of the timers of `imu`. No timer
of the board waits on the tick of FreeRTOS; the rate of the tick stays at
1000 Hz in this step.

### The simulated time

`sim` owns the `ManualTimerManager` of the logical clock, in place of
`GazeboClockDriver`:

- The first time of Gazebo sets its time, with `setNow()`, before anything
  is armed on it: the program waits for it, as `waitForFirstTime()` does
  today.
- Each later time moves it on, with `advance()`: a pass at each deadline
  in the way, at its time. An earlier time is ignored: the clock never
  goes back. Paused, Gazebo gives no time, and nothing is called.
- The calls run in the thread that receives the clock of Gazebo. They
  only post to their component.
- The manager takes every thread for the one of its passes: a timer
  destroyed in another thread during its call is an assertion, not a
  wait. So the program stops the clock of Gazebo before it destroys the
  components.

### What is left of time

`time` keeps the display time: `toDisplayTime()`, `setDisplayOffset()`
and `displayOffset()`, as
[concepts](../../architecture/concepts.md#time) defines it;
`time::Clocks`; and, on the board, its manager and `Tim5Counter` with its
`AbsCompareListener`.

What goes: `TimeManager::now()`, `createTimeout()` and `createTimer()`;
`Timeout`, `Timer`, `ClockService`, `ScheduledCall`, `AbsClockDriver`,
`AbsWakeUpListener`; the drivers `SteadyClockDriver`,
`FreeRtosClockDriver`, `EspTimerClockDriver`, `GazeboClockDriver`;
`ManualClockDriver` of the tests, which `ManualTimerManager` replaces.

The types `time::Duration` and `time::TimePoint<...>` give way to
`act::os::Clock::duration` and `act::os::Clock::time_point`, the same
64-bit microseconds. `DisplayTime` stays. `diag`, whose logs carry both
times, reads them through `time::Clocks`.

### A call after a stop

[time](../../architecture/components/time.md#risks) lists a risk: a
countdown stopped from another thread may still call once. `act_timer`
gives each call the number of its start: the callback posts it, and the
handler, which also makes the stops and the starts, drops a call whose
`isCurrent()` is false. Where there is no active object, the callback
checks it under the lock that the stops and the starts take.

## imu and baro: active objects

`AbsImuDriver`, `AbsImuDriverListener`, `FreeRtosImuDriver`,
`ManualImuDriver`, and the same four of `baro`, go.

- `ImuManager` is the handler of an `act::ao::AbsActiveObject<ImuEvent>`
  it is given, and only posts to it and handles its messages.
  `ImuEvent` is a `std::variant` of what its atomic flags say today: the
  start, a step done with its `StepResult` and the number of its step, a
  data ready, and the step deadline, the watchdog and the retry, each of
  the last three with its `StartId`. A step done whose step was aborted
  since is dropped, as `abortStep()` clears it today.
- A data ready is posted from the interrupt, as a wake-up: a flag set by
  `exchange()` keeps one at most in the queue. Its time stays in the latch
  of two words of today, so that the latest data ready gives the time, as
  today.
- The capacity is one message of each kind that can wait, plus the one
  handled, checked by a `static_assert`. A refused post is counted when it
  is a wake-up, and an assertion when it must not be lost.
- `baro` is the same, with its own events.
- The object is the program's: see [The programs](#the-programs). Its
  priority is today's, and its stack 4 KB.

## datalink: the lock and a wake-up

`AbsDatalinkDriver`, `AbsDatalinkDriverListener`, `ThreadDatalinkDriver`,
`FreeRtosDatalinkDriver`, `EspDatalinkDriver` and `ManualDatalinkDriver`
go.

- The lock is an `act::os::Mutex` of `DatalinkManager`. Its rules do not
  change ([The thread and the lock](../../architecture/components/datalink.md#the-thread-and-the-lock)):
  released around each call out of `datalink`, not recursive, usable
  before the start.
- The thread is an active object whose only message is a wake-up. A
  wake-up is posted only when none waits: a flag, cleared by the handler
  as its turn begins, so that a wake-up during a turn makes one more turn,
  as today. Its capacity is 2: the one handled and one waiting.
- The tick, every `TICK_PERIOD`, is a periodic `act::timer::Timer` of the
  system clock, whose callback posts a wake-up.
- `stop()` of the manager stops the tick and the links. The program then
  stops the active object, which returns once its last turn has ended.
- On the board, the start-up task makes the manager, after the scheduler
  starts, as today: it starts the object of `datalink` there, once the
  manager is built.

## wifi

`WifiManager` gets no active object: its callbacks already come from one
task, the event loop of ESP-IDF. Its countdown, `RECONNECT_DELAY`,
becomes an `act::timer::Timer` of the system clock; its callback checks
`isCurrent()` before it asks for a join, and the window left between the
check and the join goes to the risks of [wifi](../../architecture/components/wifi.md).

## i2c

`AbsBusGuard`, `BasepriBusGuard` and `FakeBusGuard` give way to an
`act::os::CriticalSection`, which masks the interrupts up to the limit of
the kernel as `BasepriBusGuard` does, if the shared bus:

- never takes the same guard twice, one inside the other: `act_os`
  asserts it;
- never posts, notifies, nor starts or stops a timer while it holds it.

If one of them does not hold, the guard of `i2c` stays, and
[i2c](../../architecture/components/i2c.md) says why. The raise of BASEPRI
written in `I2c1Bus` follows the same rule.

## The programs

The program owns each active object, starts it and stops it. A component
is given the object as an `act::ao::AbsActiveObject<TMsg> &`, which only
posts, and is its handler. So the unit tests drive it with
`ManualActiveObject`, and the name, priority and stack of its thread stay
in the files of the node
([CPP-10](../../../rules/coding-rules/cpp.md#cpp-10-no-preprocessor-condition-on-a-node-or-a-variant)).

- **On a board**: the active objects, the timer manager and their stacks
  are static.
  - The flight controller board starts the objects whose handler is made
    before the scheduler, then the timer manager, then the scheduler: last
    in `main`. The object of `datalink`, whose manager the start-up task
    makes, is started there, once the manager is built.
  - The Wi-Fi module makes and starts everything in `app_main()`, which
    runs with the scheduler started: each object once its handler is
    built.
- **On Linux**: the timer manager starts first, then each active object
  once its component's `init()` has succeeded. `start()` of an active
  object and of the timer manager throw `std::system_error` when the OS
  refuses the thread: the program wraps each call in a `try`, in its own
  file, and turns it into a failed start
  ([CPP-5](../../../rules/coding-rules/cpp.md#cpp-5-no-exception-thrown)).
  The destruction goes the other way: the component cancels what posts to
  it, the program stops its active object, then the component and its
  timers are destroyed, then the object. The timer manager stops once
  every component is destroyed.
- `flight-controller sim` stops the clock of Gazebo before it destroys the
  components ([The simulated time](#the-simulated-time)).

## Tests

- The unit tests of each component keep what they check today:
  `ManualActiveObject` and `ManualTimerManager` replace the manual drivers.
- New: each component drops a call of a timer stopped since
  (`beforeNextCall()` of `ManualTimerManager`).
- `sim`: a time that moves on calls at each deadline in the way; a time
  that goes back calls nothing.
- Every preset builds; the unit tests and the lint scripts pass
  ([setup](../../process/setup.md)).
- On the bench: `imu-board-check` and `baro-board-check` (rates, failures,
  stacks, and two samples at 1 kHz about 1000 µs apart), the checks of
  `datalink` on the board and the module, the `gateway`, the board check
  of the timers of each node, and a simulated flight, paused then
  accelerated.
- The board check of the timers checks the manager of the board: no call
  early, how late each one is, a deadline armed already passed, a start
  that makes a timer the first one.

## Risks

- The library moves under us until it reaches `master`.
- The manager of the board is code of our own, on the protected part of
  `AbsTimerManager`: a change of that part in the library breaks it. Only
  its board check runs it.
- `ManualTimerManager` is a tool of the tests for the library; it runs in
  `flight-controller sim` here. Its authors are told, so that it keeps
  what `sim` needs.
- The manager of one clock passed for the other compiles.
- `act_os_espidf` built through `idf_build_process()`, not checked by the
  library.

## Docs to update

- [time](../../architecture/components/time.md): the display time, the
  managers of each program, and the manager of the board.
- [imu](../../architecture/components/imu.md),
  [baro](../../architecture/components/baro.md),
  [datalink](../../architecture/components/datalink.md),
  [wifi](../../architecture/components/wifi.md),
  [sim](../../architecture/components/sim.md),
  [i2c](../../architecture/components/i2c.md): their context and their
  variants.
- [logical components](../../architecture/logical-components.md#components):
  the responsibility of `time`.
- [technology](../../architecture/technology.md): the two TBDs.
- [concepts](../../architecture/concepts.md#time), if a sentence names
  what goes.
- [CPP-22](../../../rules/coding-rules/cpp.md#cpp-22-the-logical-time-is-never-compared-by-hand):
  a timer of `act_timer` on the logical manager.
- A new ADR, 0006: the threads, active objects and timers of
  ACT-Cpp-Packages.
- [setup](../../process/setup.md) and [build](../../process/build.md), if
  a command or a setting changes.

## Left to the builder

- The exact messages of `imu` and `baro`, and their capacities.
- The stacks, measured on the bench: what the check programs read today
  through `minimumFreeStackWords()` of the drivers is read from the task
  of the active object.
- How `sim` keeps two calls of `advance()` from overlapping, if the
  transport of Gazebo can deliver two clocks at once.
- The board check of the timers, in place of the checks of `time`.
- The order in which `imu` and `baro` handle their events: the order they
  arrive in, where `onWakeUp()` reads its flags in a fixed order today.
  The state machines are checked against any order.
- The order of the commits: the libraries and the settings first, then
  `time`, then `imu` and `baro`, then `datalink`, `wifi` and `i2c`, each
  building and passing its tests.

## Calls made without the owner

1. `CONFIG_FREERTOS_HZ=1000` on the module: at the 100 Hz of ESP-IDF, a
   call of `datalink` could be 20 ms late, and it ticks every 10 ms there.
2. The tick of the board left at 1000 Hz in this step, though no timer of
   the board rests on it any more.
3. `time::Clocks`, two named references, so that a use names its clock.
4. `wifi` without an active object.
5. The receive tasks of the links unchanged. 2026-12-20: the merge of
   `main` moved the read of USART1 into the thread of `datalink`, and
   `Usart1Link` has no receive task since
   ([ADR-0006](../../decisions/0006-the-threads-active-objects-and-timers-of-act-cpp-packages.md)).
6. The guard of `i2c` replaced only under the two conditions of [i2c](#i2c).
7. A new ADR for the choice.
8. A board check of the timers kept on each node.
9. The program owns, starts and stops each active object; a component
   only posts to it and handles its messages
   ([The programs](#the-programs)).
10. On Linux, the `try` around a start that can throw is in the program.
11. The time of a data ready stays in its latch: the latest one wins, as
    today.
12. `cpp/app/sandbox`, local and not committed, is left as it is.
13. One compare channel of TIM5 for the manager of the board, where the
    two clocks use two today.
