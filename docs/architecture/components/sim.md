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
still and no call is made; accelerated, the calls follow.

The drone follows the clock of Gazebo, and Gazebo does not wait for it. TBD:
whether Gazebo must wait for each drone at each step (lockstep); blocked by
the control loop, which shows whether it keeps up when the simulation is
accelerated.

A reset of the world in Gazebo starts its time again from zero; the
logical clock never goes back, so a reset is a new flight, with the
`flight-controller` started again.

## Rules not followed

None.

## Risks

- Without lockstep, a laptop that cannot keep up lets the physics run
  ahead of the control loop, and the flight in simulation differs from
  the flight on the drone.
