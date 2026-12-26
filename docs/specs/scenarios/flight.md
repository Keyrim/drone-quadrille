# Flight <!-- omit from toc -->

Read by: any spec work or architecture work that touches this phase.
Changed: when the need changes, after the owner's approval.

## Table of contents <!-- omit from toc -->

- [Modes](#modes)
- [Prerequisites](#prerequisites)
- [What the pilot sees](#what-the-pilot-sees)
- [What ends the phase](#what-ends-the-phase)

## Modes

The pilot flies in the mode chosen in [pre-flight](pre-flight.md).

| Mode                | Sticks                                            | Throttle                                                         |
| ------------------- | ------------------------------------------------- | ---------------------------------------------------------------- |
| Acro                | Angular rates.                                    | Direct thrust.                                                   |
| Angle               | Roll and pitch angles, yaw rate. Released: level. | Direct thrust.                                                   |
| Angle + altitude    | As in angle.                                      | Vertical speed. Center: altitude held. Bottom: descent at 1 m/s. |
| Position + altitude | Horizontal speed. Released: position held.        | As in angle + altitude.                                          |
| Automatic           | None: the drone follows the flight plan.          | None.                                                            |

The pilot already flies acro, FPV style: the default limits of acro are
those of that practice. TBD: their values; blocked by the reading of the
rates the pilot flies today.

In angle, the drone leans by 55° at most, the roll and the pitch together.
The yaw turns the nose around the vertical, and not around the drone: it
does not change the lean.

In automatic, the flight plan takes the drone off, to its points, and lands
it. A stick moved beyond 20 % of its travel gives the drone back to the
pilot, in position + altitude, until the landing.

## Prerequisites

What each mode needs. Descent and return are the two modes the pilot cannot
choose: a [failsafe](failsafe.md) puts the drone in them.

| Mode                | Radio link | IMU | Barometer | GPS |
| ------------------- | ---------- | --- | --------- | --- |
| Acro                | Yes        | Yes | No        | No  |
| Angle               | Yes        | Yes | No        | No  |
| Angle + altitude    | Yes        | Yes | Yes       | No  |
| Position + altitude | Yes        | Yes | Yes       | Yes |
| Automatic           | Yes        | Yes | Yes       | Yes |
| Descent             | No         | Yes | Yes       | No  |
| Return              | No         | Yes | Yes       | Yes |

The GPS is there with a 3D fix and at least 8 satellites.

The prerequisites of the chosen mode are checked at [arming](arming.md),
then all along the flight: when one is lost, the [failsafe](failsafe.md)
says what the drone does.

## What the pilot sees

On the ground, live: the state of the drone, the active mode, its
telemetry, its errors.

## What ends the phase

- The drone lands, then is disarmed: back to [pre-flight](pre-flight.md).
  It disarms by itself 2 s after it detects its landing.
- The emergency stop: the pilot flips the arm switch back, wherever the
  drone is. The motors stop at once, the drone falls, and is disarmed:
  back to [pre-flight](pre-flight.md). As a backup, a button of the web
  page does the same; it is protected against an accidental press.
- A [failsafe](failsafe.md) cuts the motors: back to
  [pre-flight](pre-flight.md).
- The flight software is stuck: the drone resets, back to
  [power-up](power-up.md).
