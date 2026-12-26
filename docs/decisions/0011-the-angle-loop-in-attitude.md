# ADR-0011: The angle loop runs in attitude <!-- omit from toc -->

Read by: anyone who adds a flight mode that holds something, or who changes what `flight` gives
`attitude`.
Changed: never once accepted; a new ADR supersedes it.

Status: proposed
Date: 2026-12-26

## Table of contents <!-- omit from toc -->

- [Context](#context)
- [Options considered](#options-considered)
- [Decision](#decision)
- [Consequences](#consequences)

## Context

In the [angle mode](../specs/scenarios/flight.md#modes), a stick asks for a lean, and the drone
holds it. A loop compares the lean with the one asked, and gives rates to the control of `attitude`,
which follows them already. In acro, `flight` gives these rates itself, from the sticks, at each
frame of the radio: every 7 ms. `attitude` estimates the orientation and controls the rates at each
sample of the IMU: every 1 ms ([ADR-0007](0007-the-control-loop-in-a-thread-of-its-own.md)).

## Options considered

- **In `attitude`, before the control of the rates.** Pro: the loop runs at each sample, on the
  orientation of that very turn, with no thread and no delay added; it stops with the control, on a
  cut or a loss. Con: `attitude` takes two kinds of setpoint.
- **In `flight`, at each frame of the radio.** Pro: `attitude` does not change. Con: the lean is
  corrected every 7 ms, from an orientation read in another thread: the gain must be lower. With no
  frame, nothing holds the lean: the last rate goes on until the radio is lost, for 200 ms.
- **In a component of its own**, between the two. Pro: each one does a single thing. Con: a thread
  and a queue more, or a call from the loop of `attitude`, for a calculation of a few lines that
  keeps nothing from a turn to the next.

## Decision

The angle loop runs in `attitude`, in the turn of each sample. `flight` chooses the mode, turns the
sticks into rates or into angles, and gives `attitude` one or the other.

## Consequences

- `AttitudeManager::setSetpoint()` takes two models: rates, or angles with a yaw rate around the
  vertical. The control of the rates is told one thing of it: in angle, with the throttle down, the
  drone may be landed, and the integral fades.
- A frame that does not come leaves the drone at its last lean, held, until the radio is lost.
- `attitude` still knows no mode: it does not know why it is asked for angles.
- A mode that holds more, an altitude or a position, adds its loop above this one, and gives angles.
  Where it runs is another decision.
