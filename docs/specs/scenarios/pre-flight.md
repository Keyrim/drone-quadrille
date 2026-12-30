# Pre-flight <!-- omit from toc -->

Read by: any spec work or architecture work that touches this phase.
Changed: when the need changes, after the owner's approval.

## Table of contents <!-- omit from toc -->

- [What the pilot does](#what-the-pilot-does)
- [Calibration](#calibration)
- [What the pilot sees](#what-the-pilot-sees)
- [What ends the phase](#what-ends-the-phase)

## What the pilot does

From the ground, the drone disarmed:

- Calibrates the sensors.
- Tunes the parameters of the drone. Among them the motor cap, 100 %: no
  motor command goes above it, whatever happens. A tuned parameter
  survives a power-up.
- Chooses the flight mode, among those of [flight](flight.md): acro or
  angle, by a switch of the radio, read as the drone arms. The mode is
  chosen here and the pilot cannot change it in flight: the switch does
  nothing then. Reason: changing mode in flight is a source of pilot error
  and of complexity that nothing justifies.
- For an automatic flight, prepares the flight plan.
- Reads a recorded flight back: what the drone measured, what it was
  asked, its errors.

TBD: how the other modes are chosen; blocked by the first of them.

TBD: what a flight plan holds, and whether it is prepared entirely here or
given order by order during the flight; blocked by the work on automatic
flight.

## Calibration

A calibration is never automatic: the pilot starts it from the ground, and
follows a set sequence.

TBD: which sensors it covers, and the steps of each sequence; blocked by
the study of what each sensor needs.

## What the pilot sees

The state of the drone, live: its sensors, its errors, its battery, and
whether it can be armed in the chosen mode. If not, the prerequisite that
is missing.

On the drone, with no ground, its LED says that it is ready to arm, or what is
missing ([hmi](../../architecture/components/hmi.md#what-the-led-says)).

Every flight is recorded on the ground, with the errors it raised, even
those that have cleared since.

## What ends the phase

- The pilot makes the arm gesture, and the drone accepts it:
  [arming](arming.md).
- The pilot unplugs the battery.
