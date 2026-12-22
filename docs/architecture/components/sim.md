# sim <!-- omit from toc -->

Read by: anyone who works on the simulation platform, or on what the
flight controller exchanges with Gazebo.
Changed: when the realisation of `sim` changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
- [Time](#time)
- [The drone and the world](#the-drone-and-the-world)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)

## Code

[`cpp/lib/sim`](../../../cpp/lib/sim). The files that Gazebo loads are in its
`gazebo/`; [setup](../../process/setup.md#simulation) says how to start it.

## Time

The logical clock of a simulated drone is the simulated time of Gazebo:
`SimManager` reads the topic `/clock` with gz-transport, and moves its
`act::timer::ManualTimerManager` to it: `logicalTimers()` is the logical
clock of the drone, the manager of the timers of the components.
Gazebo publishes it at each physics step, and goes on publishing the same
time while paused: paused, the time stands still and no call is made. One
simulation runs several flights, so a drone finds the time of Gazebo far
from zero: `SimManager::init()` returns once it has the first time of
Gazebo, and fails if none comes, so nothing is armed on the logical clock
before it is known.

The drone follows the clock of Gazebo, and Gazebo does not wait for it. TBD:
a lockstep, where Gazebo waits at each step for the motor commands of each
drone; blocked by the control loop, whose motor commands are the answer of
the drone.

The first time of Gazebo sets the time of the timers; a later one moves
it by the difference, with one call per deadline in the way, at its time,
in the thread of gz-transport, with the mutex of `SimManager` held: a step
longer than a period, or several steps received at once, as when the
simulation is accelerated, misses none. A time that is not later does
nothing. The calls of a timer and `stop()` never overlap: that mutex is
held while a time is taken. `stop()` returns once a time being taken is
done, and no time is taken after it: the program calls it first when it
stops, so no timer of the logical clock is called while the components
stop and are destroyed.

A reset of the world in Gazebo starts its time again from zero, and the
logical clock never goes back: a reset during a flight stops the
`flight-controller` of each simulated drone. TBD: how the reset is
detected; until then, the logical clock stands still after a reset, until
the time of Gazebo passes the time it had.

## The drone and the world

The [model](../../../cpp/lib/sim/gazebo/quad/model.sdf) `quad` has the three sensors
of the drone: the IMU, a sample per step of the physics, the compass and the
barometer. Their noise and their bias are in the model, so the drone does not know
them, and the exact attitude is left out of the message of the IMU. Their topics hold
the name of the drone; those of the autopilot are fixed, for one drone.

Debt: the masses and the motors are those of the example quadcopter of Gazebo, the X3,
for which the autopilot of Gazebo that flies the model is set. Both go when the drone
gives its own motor commands, for the figures of the 5-inch.

The [world](../../../cpp/lib/sim/gazebo/flight.sdf) `flight` gives its magnetic field by
hand, so that the magnetic north is exactly its Y axis. Its window has no panel that
sets the pose of the drone: the gyroscope does not see such a move.

## Rules not followed

- [CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected):
  `sim` logs nothing: `SimManager` is made before [diag](diag.md), as it
  gives the timers of the logical clock, whose time each log carries. Its
  failures are returned to the program.

## Risks

- A push of the mouse that spins the drone above about 50 rad/s, faster than the
  gyroscope measures, can make the physics diverge at a step of 1 ms: Gazebo then stops
  with an error of ODE, and its window stays. Close it, and start Gazebo again.
- Without lockstep, a laptop that cannot keep up lets the physics run
  ahead of the control loop, and the flight in simulation differs from
  the flight on the drone.
- When the `flight-controller` stops while Gazebo publishes, a message of
  the clock already being handled may still run in `SimManager` after it
  is gone: gz-transport does not wait for it.
