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
`SimManager` reads the topic `/clock` with gz-transport, and gives
`GazeboClockDriver` to [time](time.md) as the driver of the logical clock.
Gazebo publishes it at each step, paused included: paused, the time stands
still and no call is made; accelerated, the calls follow. One simulation
runs several flights, so a drone finds the time of Gazebo far from zero:
`SimManager::init()` returns once it has the first time of Gazebo, and
fails if none comes, so nothing is armed on the logical clock before it is
known.

The drone follows the clock of Gazebo, and Gazebo does not wait for it. TBD:
whether Gazebo must wait for each drone at each step (lockstep); blocked by
the control loop, which shows whether it keeps up when the simulation is
accelerated.

A reset of the world in Gazebo starts its time again from zero, and the
logical clock never goes back: a reset during a flight stops the
`flight-controller` of each simulated drone. TBD: how the reset is
detected; until then, the logical clock stands still after a reset, until
the time of Gazebo passes the time it had.

## Rules not followed

None.

## Risks

- Without lockstep, a laptop that cannot keep up lets the physics run
  ahead of the control loop, and the flight in simulation differs from
  the flight on the drone.
- When the `flight-controller` stops while Gazebo publishes, a message of
  the clock already being handled may reach the driver after
  `SimManager` is gone: gz-transport does not wait for it.
