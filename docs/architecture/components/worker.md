# worker <!-- omit from toc -->

Read by: anyone who gives a piece of software a task of its own on a board,
or who ports `worker` to a node.
Changed: when the realisation of `worker` changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
- [Variants](#variants)
- [Inside](#inside)
- [Debt](#debt)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)

## Code

[`cpp/lib/worker`](../../../cpp/lib/worker): the task woken by a task or by
an interrupt, written once. It is a library, not a component: it has no
responsibility of its own in the drone, so it has no manager and no line in
the [logical components](../logical-components.md#components), as
[i2c](i2c.md).

Each user makes its own worker, with its own name, priority and stack: the
code is shared, not the task, so a slow user delays no other. The program
makes the worker and gives it, by reference, to the code that uses it,
which starts it. `AbsWorker`
([abs_worker.hpp](../../../cpp/lib/worker/include/worker/services/abs_worker.hpp))
is that interface:

- `start()` makes the task, once, given the listener it calls; it answers
  `NO_CONTEXT` when the task cannot be made.
- `wakeUp()` asks a call of the listener, from a task;
  `wakeUpFromInterrupt()` the same, from an interrupt.

The listener, `AbsWorkerListener`
([abs_worker_listener.hpp](../../../cpp/lib/worker/include/worker/services/abs_worker_listener.hpp)),
is called in the task, `onWakeUp()`, never twice at once. Several wake-ups
before a call make one call, and one that comes during a call makes one
more after it. So a user posts what came, a flag set by an interrupt or by
a countdown of [time](time.md#risks), then wakes its worker; in
`onWakeUp()` it takes every event posted. The contract of each call is in
those two headers.

`worker` is not the active object that
[technology](../technology.md#choices) leaves TBD: it has no queue, and
holds no event. It is the task a component of the board had, written once:
it makes no new choice, so it has no ADR.

## Variants

`quadrille-worker` holds the two interfaces, headers only, the same on every
node. The code of each node is in its own target, which the program links:

| Piece            | Target                       | What it is                                                                                                                                                                                    |
| ---------------- | ---------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `FreeRtosWorker` | `quadrille-worker-stm32f405` | A FreeRTOS task on the flight controller board, woken by a task notification. Its owner gives its name, its priority and its stack; `minimumFreeStackWords()` gives what the stack left free. |
| `ManualWorker`   | None: a header of `tests/`   | The task is the test: a wake-up is kept until the test runs it with `runPending()`, and the test sets what `start()` answers. The one fake of `worker`, for the unit tests of every library.  |

`ManualWorker`
([manual_worker.hpp](../../../cpp/lib/worker/tests/manual_worker.hpp)) is
in the `tests/` of `worker`; the unit tests of a library that uses it add
that folder to their include path. No worker runs on the laptop nor on the
Wi-Fi module: no piece of software that uses one runs there yet.

## Inside

`FreeRtosWorker`
([freertos_worker.hpp](../../../cpp/lib/worker/include/worker/stm32f405/freertos_worker.hpp))
makes its task with `xTaskCreateStatic()`, on the stack its owner holds:
nothing is allocated. The task waits for a notification, takes every
notification given meanwhile at once, then calls the listener: so several
wake-ups make one call. A second `start()` does nothing, and answers `OK`:
the task runs already. A wake-up before `start()` is dropped, as there is
no task to wake: a user starts its worker before what may wake it, its
interrupts and its countdowns.

`wakeUpFromInterrupt()` switches to the task at the end of the interrupt
when the task is more urgent than the one interrupted. The interrupt that
calls it has a priority at which FreeRTOS may be called: the priority of
the most urgent that may call FreeRTOS, or a less urgent one.

`start()` is called before the scheduler of FreeRTOS starts, or from a
task.

## Debt

- `worker` has no stop, no lock and no queue. The tasks that need more are
  written by hand, each for its node: the clocks of [time](time.md), the
  thread and the lock of [datalink](datalink.md#the-thread-and-the-lock),
  and the tasks of the Wi-Fi module, which wait on the UART driver of
  ESP-IDF or on sockets. They stay as they are until the owner chooses to
  move them, onto `worker` or onto the active object.

## Rules not followed

- [CPP-19](../../../rules/coding-rules/cpp.md#cpp-19-one-manager-per-component):
  `worker` has no manager: it is a library. The program makes the worker,
  and gives it to the code that starts it.
- [CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected):
  `worker` logs nothing: it has no logger. A task that cannot be made is
  returned as `NO_CONTEXT` to the code that starts the worker, which logs
  it or returns it in turn.

## Risks

- Each task adds its stack to the RAM of the board. Its owner sizes it, and
  `minimumFreeStackWords()` measures it on the bench.
- A listener runs at the priority of its owner: a long call delays every
  task below it, and a wake-up that comes during it waits for its end.
