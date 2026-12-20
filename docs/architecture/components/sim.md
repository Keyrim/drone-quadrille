# sim <!-- omit from toc -->

Read by: anyone who works on the simulation platform, or on what the
flight controller exchanges with Gazebo.
Changed: when the realisation of `sim` changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
- [Time](#time)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)

## Code

[`cpp/lib/sim`](../../../cpp/lib/sim).

## Time

The logical clock of a simulated drone is the simulated time of Gazebo:
`SimManager` reads the topic `/clock` with gz-transport, and moves its
`act::timer::ManualTimerManager` to it: `logicalTimers()` is the logical
clock of the drone, the manager of the timers of the components. It also
gives `GazeboClockDriver` to [time](time.md) as the driver of the old
logical clock, until that is removed.
Gazebo publishes it at each physics step, and goes on publishing the same
time while paused: paused, the time stands still and no call is made. The
time moves by whole steps, and a call is made when a time received reaches
its deadline: a period shorter than the step, or several steps received at
once, as when the simulation is accelerated, skips periods, counted by
`Timer::missedPeriods()`. One simulation
runs several flights, so a drone finds the time of Gazebo far from zero:
`SimManager::init()` returns once it has the first time of Gazebo, and
fails if none comes, so nothing is armed on the logical clock before it is
known.

The drone follows the clock of Gazebo, and Gazebo does not wait for it. TBD:
a lockstep, where Gazebo waits at each step for the motor commands of each
drone; blocked by the control loop, whose motor commands are the answer of
the drone.

The first time of Gazebo sets the time of the timers; a later one moves
it by the difference, with a call at each deadline in the way, at its time,
in the thread of gz-transport. A time that is not later does nothing. The
calls of a timer and `stop()` never overlap: one mutex is held while a time
is taken. `stop()` returns once a time being taken is done, and no time is
taken after it: the program calls it first when it stops, so no timer of
the logical clock is called while the components stop and are destroyed.

A reset of the world in Gazebo starts its time again from zero, and the
logical clock never goes back: a reset during a flight stops the
`flight-controller` of each simulated drone. TBD: how the reset is
detected; until then, the logical clock stands still after a reset, until
the time of Gazebo passes the time it had.

## Rules not followed

- [CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected):
  `sim` logs nothing: `SimManager` is made before [diag](diag.md), as it
  gives [time](time.md) the driver of the logical clock, and `diag` needs
  `time`. Its failures are returned to the program.

## Risks

- Without lockstep, a laptop that cannot keep up lets the physics run
  ahead of the control loop, and the flight in simulation differs from
  the flight on the drone.
- When the `flight-controller` stops while Gazebo publishes, a message of
  the clock already being handled may reach the driver after
  `SimManager` is gone: gz-transport does not wait for it.
