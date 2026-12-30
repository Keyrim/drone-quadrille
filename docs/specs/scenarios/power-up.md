# Power-up <!-- omit from toc -->

Read by: any spec work or architecture work that touches this phase.
Changed: when the need changes, after the owner's approval.

## Table of contents <!-- omit from toc -->

- [What the pilot does](#what-the-pilot-does)
- [What the drone does](#what-the-drone-does)
- [What the pilot sees](#what-the-pilot-sees)
- [What ends the phase](#what-ends-the-phase)

## What the pilot does

Plugs the battery in.

## What the drone does

- It tests itself: its sensors answer and are consistent. The self-test
  never fails for good: the drone retries until it passes.
- It reaches the ground, with no action from the pilot.

## What the pilot sees

- On the ground, every drone that is powered up, with the version of its
  software.
- For each drone, what its self-test is still waiting for.
- On the drone, with no ground: its LED says what is missing to arm
  ([hmi](../../architecture/components/hmi.md#what-the-led-says)).

## What ends the phase

The self-test passed and the ground is reached: the drone is in
[pre-flight](pre-flight.md).
