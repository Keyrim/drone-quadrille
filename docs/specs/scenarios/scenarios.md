# Scenarios <!-- omit from toc -->

Read by: any spec work, any architecture work.
Changed: when the need changes, after the owner's approval.

## Table of contents <!-- omit from toc -->

- [The story](#the-story)
- [Phases](#phases)

## The story

One scenario: a flight, from the battery plugged in to the battery
unplugged. It goes through four phases, the same on every platform.

```mermaid
stateDiagram-v2
    direction TB
    [*] --> PowerUp: battery plugged in
    PowerUp --> PreFlight: self-test passed, ground reached
    PreFlight --> Arming: arm gesture, accepted
    Arming --> PreFlight: disarmed
    Arming --> Flight: take-off
    Flight --> PreFlight: landing, or motor cut
    Flight --> PowerUp: reset
    PreFlight --> [*]: battery unplugged
```

The battery can be unplugged in any phase; the diagram shows only the
normal end.

## Phases

| Phase                       | What happens                                                                                     | Started by                                          |
| --------------------------- | ------------------------------------------------------------------------------------------------ | --------------------------------------------------- |
| [Power-up](power-up.md)     | The drone tests itself and reaches the ground.                                                   | The battery being plugged in, or a reset.           |
| [Pre-flight](pre-flight.md) | The drone is disarmed. The pilot calibrates, configures, reads a flight back, prepares the next. | The end of the power-up, a landing, or a motor cut. |
| [Arming](arming.md)         | The drone starts its motors.                                                                     | The pilot, by the arm gesture.                      |
| [Flight](flight.md)         | The drone flies, in the chosen flight mode, or in the one a [failsafe](failsafe.md) puts it in.  | The pilot, or the flight plan, by taking off.       |

Numeric values are defaults, tunable from the ground. Each one is given in
the phase that uses it.
