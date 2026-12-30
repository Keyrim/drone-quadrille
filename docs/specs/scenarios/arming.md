# Arming <!-- omit from toc -->

Read by: any spec work or architecture work that touches this phase.
Changed: when the need changes, after the owner's approval.

## Table of contents <!-- omit from toc -->

- [What the pilot does](#what-the-pilot-does)
- [What the drone does](#what-the-drone-does)
- [What the pilot sees](#what-the-pilot-sees)
- [What ends the phase](#what-ends-the-phase)

## What the pilot does

Flips the arm switch of the radio.

The gesture must be fresh: after a power-up, a reset or a motor cut, a
switch left in the armed position does not arm. The pilot flips it back,
then again.

## What the drone does

It arms only when every condition is met:

- the [prerequisites](flight.md#prerequisites) of the chosen mode are met;
- no error forbids flight;
- the battery is above its warning threshold;
- the throttle is low;
- it is tilted by less than 25°.

Otherwise nothing changes: the drone stays in
[pre-flight](pre-flight.md), which shows what is missing.

## What the pilot sees

Armed: the motors idle, and the LED of the drone says so
([hmi](../../architecture/components/hmi.md#what-the-led-says)).

## What ends the phase

- The drone takes off: [flight](flight.md).
- The pilot flips the arm switch back: the drone is disarmed, back to
  [pre-flight](pre-flight.md).
- 10 s armed without taking off: the drone disarms by itself, back to
  [pre-flight](pre-flight.md).
