# Failsafe <!-- omit from toc -->

Read by: any spec work or architecture work that touches what the drone
does on a failure.
Changed: when the need changes, after the owner's approval.

## Table of contents <!-- omit from toc -->

- [Principle](#principle)
- [Fallback modes](#fallback-modes)
- [Prerequisite lost](#prerequisite-lost)
- [Other triggers](#other-triggers)
- [Motor cut](#motor-cut)
- [Taking back control](#taking-back-control)
- [What the pilot sees](#what-the-pilot-sees)

## Principle

A failsafe is not a phase: it is what the drone does by itself, in
[flight](flight.md), when it loses a prerequisite of its mode. It changes
mode, to one whose prerequisites are still met. When none is left, it cuts
its motors.

## Fallback modes

- **Descent.** The drone descends in place, down to the ground, then
  disarms.
- **Return.** The drone flies back above its start, the point where it was
  armed, lands, then disarms.

## Prerequisite lost

The mode the drone goes to. "None": the mode does not need what is lost,
the flight goes on.

| Lost       | Acro      | Angle     | Angle + altitude | Position + altitude | Automatic | Descent   | Return    |
| ---------- | --------- | --------- | ---------------- | ------------------- | --------- | --------- | --------- |
| Radio link | Motor cut | Motor cut | Descent          | Return              | Return    | None      | None      |
| IMU        | Motor cut | Motor cut | Motor cut        | Motor cut           | Motor cut | Motor cut | Motor cut |
| Barometer  | None      | None      | Angle            | Angle               | TBD       | TBD       | TBD       |
| GPS        | None      | None      | None             | Angle + altitude    | Descent   | None      | Descent   |

The radio link is lost when the drone has received no valid information
from the radio for the loss timeout, 200 ms.

The three TBD are blocked by the same question: what the drone does with
no barometer and no pilot on the sticks.

## Other triggers

- **Battery critical.** A warning on the ground in every mode, and a return
  in automatic. Never a motor cut: whatever flight time the battery still
  gives is taken. TBD: the warning and the critical thresholds; blocked by
  the first readings of the battery voltage.
- **Crash or flip-over.** The drone is far from the attitude it is asked:
  motor cut. Not detected in acro, where a flip is a normal move.
- **Flight software stuck.** The drone resets: its motors stop and it
  falls. Picking a flight up after a reset is not handled.

## Motor cut

The motors stop at once, and the drone falls. It is disarmed: nothing
restarts the motors but a new [arming](arming.md), with a fresh gesture.
Reason: a 5-inch falls from low height, re-arming while falling makes no
sense, and a reversible cut risks an unwanted motor restart, for example on
the ground after the fall.

## Taking back control

In descent or in return, as in automatic, a stick moved beyond 20 % of its
travel gives the drone back to the pilot: in the chosen mode when its
prerequisites are met again, otherwise in the closest mode whose
prerequisites are met.

## What the pilot sees

On the ground: the active mode, and when the drone changed it by itself,
what was lost. When the drone is no longer heard, the ground says so.
