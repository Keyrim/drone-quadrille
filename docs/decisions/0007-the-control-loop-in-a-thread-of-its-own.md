# ADR-0007: The control loop in a thread of its own <!-- omit from toc -->

Read by: anyone who adds a sensor to the control loop, or who gives a thread its
priority.
Changed: never once accepted; a new ADR supersedes it.

Status: proposed
Date: 2026-12-22

## Table of contents <!-- omit from toc -->

- [Context](#context)
- [Options considered](#options-considered)
- [Decision](#decision)
- [Consequences](#consequences)

## Context

The control loop goes from the measures of the sensors to the commands of the
motors, with the same code on the board and in simulation. Two components were
drawn for it, `attitude-estimation` and `attitude-control`, and nothing said which
thread runs them. `imu` gives a sample every millisecond, and must be free again
for the next one; the barometer and the GPS have threads of their own.

## Options considered

What runs the loop:

- **A chain of calls from the thread of `imu`.** Pro: nothing to add. Con: a slow
  calculation makes `imu` miss samples, and the other sensors call the estimation
  from their own threads.
- **A thread of its own, woken by a timer at 1 kHz.** Pro: one thing wakes it.
  Con: out of step with the IMU, a sample waits up to 1 ms, or is skipped.
- **A thread of its own, woken by the IMU, with a timer as a backup.** Pro: each
  sample is used as it comes, and the loop goes on without the IMU. Con: one
  thread more, and two things that wake it.

Where the loop is:

- **A function of the program.** Pro: no component. Con: written twice, for the
  board and for the simulation, and out of the unit tests.
- **A component over the two others.** Pro: they stay as they are drawn. Con: one
  more, which decides nothing.
- **One component in place of the two.** Pro: nothing to join. Con: it holds two
  responsibilities.

The threads in simulation:

- **Those of the board.** Pro: closer to it. Con: the order between the sensors
  changes from one run to the next.
- **One for everything.** Pro: the same order at each run, which a
  [lockstep](../architecture/components/sim.md#time) needs. Con: it hides the
  races between threads.

## Decision

- The loop has a thread of its own, woken by the sample of the IMU, with a timer
  as a backup after 10 ms of silence, when `imu` says that it is lost.
- One component, [attitude](../architecture/components/attitude.md#the-loop),
  takes the place of the two. Its manager runs the loop, and owns a service that
  estimates and one that controls.
- In simulation, one thread runs everything, but for the timers of the system
  clock, `datalink` and `telemetry`.
- On the board, `imu` is above `attitude`, so that the next read starts on time,
  and what can wait for a turn is below:

  | Thread                    | Priority |
  | ------------------------- | -------- |
  | The timers                | 7        |
  | `imu`                     | 6        |
  | `attitude`                | 5        |
  | `datalink`, `rc`, `baro`  | 4        |
  | `telemetry`, the start-up | 3        |

## Consequences

- A slow turn does not delay `imu`: the samples it misses are written over, and
  counted.
- While the IMU is silent, the loop goes on, ten times slower. The
  [failsafe](../specs/scenarios/failsafe.md) stays with `flight`.
- In `flight-controller` `board`, `datalink`, `telemetry` and the start-up go down
  by one priority when `attitude` joins them.
- The simulation hides a race between `imu` and `attitude`: a unit test with two
  threads and `attitude-board-check` look for one
  ([tests](../process/tests.md#manual-tests)).
