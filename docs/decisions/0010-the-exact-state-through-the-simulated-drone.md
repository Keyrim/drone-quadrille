# ADR-0010: The exact state published by the simulated drone <!-- omit from toc -->

Read by: anyone who changes how the exact state of a simulated drone is recorded, or who
compares it with what the drone estimates.
Changed: never once accepted; a new ADR supersedes it.

Status: accepted
Date: 2026-12-25

## Table of contents <!-- omit from toc -->

- [Context](#context)
- [Options considered](#options-considered)
- [Decision](#decision)
- [Consequences](#consequences)

## Context

Gazebo knows the exact state of a simulated drone: its orientation, its angular rate, its
position and its speed, without the noise of the sensors. Recorded beside what the drone
estimates, it says how far the estimate is from the truth. The architecture gave this to
the ground: the `backend` was to read the exact state from Gazebo, and to record it with
the flight. Nothing of that path was written. Since then, Gazebo waits for the drone at
each step ([ADR-0008](0008-gazebo-waits-for-the-drone.md)), and sends it the measures of
the step.

## Options considered

- **The `backend` reads Gazebo.** Pro: the program of the drone never holds the exact
  state, and the link with the ground does not carry it. Con: the `backend` depends on
  Gazebo; two sources, by two paths, are to be put side by side by their times; and
  Gazebo does not publish the poses of its topic at each step: 59 a simulated second, for
  1000 steps, as measured at real time on 2026-12-25, on commit `24a2c78`.
- **The program of the drone publishes it.** The plugin of Gazebo adds it to the frame of
  each step, and `sim` publishes it in the telemetry of the drone. Pro: one sample per
  step, at the time of the sample of the IMU, by the path that the estimate takes. Con:
  the link with the ground carries it, and the program that estimates holds the truth.

## Decision

- The program of the drone publishes it, as the owner proposed:
  [sim](../architecture/components/sim.md#the-exact-state) does, in the telemetry.
- The `backend` reads nothing from Gazebo.

## Consequences

- One file and one clock for both: the exact state and the estimate are in the CSV file of
  the drone, on the same rows when their groups have the same rate.
- Every flight in simulation can have the exact state, with no other program: it is on or
  off by its rate, as any group of [telemetry](../architecture/components/telemetry.md).
- It has a cost on the link with the ground: 24 bytes for a sample of each of the four
  groups, so 24 KB/s at 1000 Hz. The link of a simulated drone stays on the laptop.
- No flight component has access to it: `sim` gives it to the telemetry only.
- The groups exist in simulation only: the file of a real drone does not have their
  columns.
