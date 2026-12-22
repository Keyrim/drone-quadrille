# ADR-0007: The control loop in a thread of its own <!-- omit from toc -->

Read by: anyone who adds a sensor to the control loop, who changes what runs
in it or what wakes it, or who gives a thread its priority.
Changed: never once accepted; a new ADR supersedes it.

Status: proposed
Date: 2026-12-22

## Table of contents <!-- omit from toc -->

- [Context](#context)
- [Options considered](#options-considered)
  - [The thread of the loop](#the-thread-of-the-loop)
  - [The place of the loop](#the-place-of-the-loop)
  - [What wakes the loop](#what-wakes-the-loop)
  - [The threads in simulation](#the-threads-in-simulation)
- [Decision](#decision)
  - [Decided by the owner](#decided-by-the-owner)
  - [Calls made without the owner](#calls-made-without-the-owner)
- [Consequences](#consequences)

## Context

The control loop goes from the measures of the sensors to the commands of the
motors: estimate the attitude, calculate the commands, pass them on. It runs
on the flight controller board and in simulation, with the same code
([QG-2](../specs/context.md#quality-goals)).

Two components were drawn for it, `attitude-estimation` and
`attitude-control`, and none for the loop itself: which thread runs it, and
what puts the two together. The estimation, the first of the two written, ran
in the calls of [imu](../architecture/components/imu.md).

What weighs on the choice:

- `imu` gives a sample every millisecond, in its thread, which must be free
  again for the read of the next one.
- The barometer and the GPS give their measures less often, each in a thread
  of its own.
- An IMU that is lost is told once, then gives no call until it is back.
- A component has one manager, which delegates to services when it is too
  large ([CPP-19](../../rules/coding-rules/cpp.md#cpp-19-one-manager-per-component)).

## Options considered

### The thread of the loop

- **A thread of its own.** The sensors leave their last measure, and the loop
  takes what is new. Pro: one thread holds all of the calculation, and a slow
  one does not delay the read of the IMU. Con: one thread, and one copy per
  sensor, more.
- **A chain of calls from the thread of `imu`.** Pro: nothing to add. Con: the
  barometer and the GPS would call the estimation from threads of their own,
  and a slow calculation makes `imu` miss samples.

### The place of the loop

- **The manager of one component, `attitude`, over a service that estimates
  and one that controls.** Pro: one component fewer, and nothing to join two
  managers. Con: one component holds two responsibilities.
- **A component of its own, `control-loop`, over the managers of
  `attitude-estimation` and `attitude-control`.** Pro: the components stay as
  they are drawn. Con: one more, which decides nothing.
- **A function of the program.** Pro: no component. Con: one for the board and
  one for the simulation; and what wakes the loop and guards its data is code
  to test, not assembly.

### What wakes the loop

- **The sample of the IMU, with a timer as a backup.** Pro: each sample is
  used as it comes, and the loop goes on without the IMU. Con: two things wake
  the loop, and their order is to be handled.
- **A timer at 1 kHz.** Pro: simpler, one thing wakes the loop. Con: it is not
  in step with the IMU: a sample waits up to 1 ms, and is at times skipped, or
  missing at a turn.

### The threads in simulation

- **One thread for everything.** Pro: the same order at each run, and a step
  of the simulation has a clear end, which a
  [lockstep](../architecture/components/sim.md#time) needs. Con: it does not
  show the bugs between threads.
- **The threads of the board.** Pro: closer to the board. Con: the order
  between the sensors changes from one run to the next, and a step that gives
  no command is a special case for a lockstep.

## Decision

The control loop is run by the manager of one component,
[attitude](../architecture/components/attitude.md#the-loop), in a thread of
its own that the IMU wakes, with a timer as a backup, as
[decided by the owner](#decided-by-the-owner), with the
[calls made without the owner](#calls-made-without-the-owner).

### Decided by the owner

- The loop has a thread of its own. No chain of calls goes from a sensor to
  the motors.
- The sample of the IMU wakes it, with a timer as a backup.
- One component, `attitude`, takes the place of `attitude-estimation` and
  `attitude-control`. Its manager runs the loop, and owns a service that
  estimates and one that controls.

### Calls made without the owner

The owner approved them with the design as a whole.

- The time of the backup: a turn when the IMU gave nothing for 10 ms of the
  logical clock, the time after which `imu` says that it is lost.
- The priorities on the board, of the 8 of FreeRTOS. `imu` is above
  `attitude`, so that the read of the next sample starts on time while the
  loop calculates; what can wait for a turn of the loop is below:

  | Thread                    | Priority |
  | ------------------------- | -------- |
  | The timers                | 7        |
  | `imu`                     | 6        |
  | `attitude`                | 5        |
  | `datalink`, `rc`, `baro`  | 4        |
  | `telemetry`, the start-up | 3        |

- One thread for everything in simulation, but for the timers of the system
  clock, `datalink` and `telemetry`, which keep theirs.

## Consequences

- A slow turn does not delay the read of the IMU. Its samples are then written
  over, and counted.
- A component that gives a measure to the loop leaves it and goes on: it never
  waits for a turn.
- The attitude is told in the thread of `attitude`, no longer in the one of
  `imu`.
- While the IMU is silent, the loop goes on, ten times slower: the motors will
  still get a command at each turn. Which one is the design of the control;
  the [failsafe](../specs/scenarios/failsafe.md) stays with `flight`.
- The board holds one stack more, of 4 KB.
- In `flight-controller` `board`, `datalink`, `telemetry` and the start-up task
  go down by one priority when `attitude` joins them.
- The simulation hides a race between `imu` and `attitude`: a unit test with two
  threads and `attitude-board-check` look for one
  ([tests](../process/tests.md#manual-tests)).
