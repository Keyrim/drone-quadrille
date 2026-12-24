# ADR-0009: The radio read by the simulated drone itself <!-- omit from toc -->

Read by: anyone who changes how the pilot commands reach a simulated drone, or who
flies several at once.
Changed: never once accepted; a new ADR supersedes it.

Status: proposed
Date: 2026-12-24

## Table of contents <!-- omit from toc -->

- [Context](#context)
- [Options considered](#options-considered)
- [Decision](#decision)
- [Consequences](#consequences)

## Context

The pilot flies a simulated drone with the radio that flies the real one, plugged into
the laptop by USB. The real drone reads its receiver with
[rc](../architecture/components/rc.md). For a simulated one, the architecture gave the
radio to the ground: the `backend` was to read it, and to send the sticks to the drone
over [datalink](../architecture/components/datalink.md). Nothing of that path was
written.

## Options considered

- **Through the `backend`, then `datalink`.** Pro: the pilot chooses on the ground the
  drone that the radio flies. Con: a component on the ground, messages, and a second
  loss of the link to detect, for a radio plugged into the laptop that runs the drone.
- **Read by the simulated drone, with a backend of `rc`.** Pro: the shortest path, with
  the least delay; the rest of `rc`, its loss of the link included, is the code of the
  real drone. Con: the radio flies only the drone that holds it, and nothing on the
  ground chooses which.

## Decision

- The simulated drone reads the radio itself, with a backend of `rc`, the
  [USB radio](../architecture/components/rc.md#the-usb-radio).
- One radio flies one drone. Several simulated drones flown at once are several radios.
- The sticks do not go through the `backend`, now nor later: the owner refuses it, as
  too complicated.

## Consequences

- A simulated drone flies with no `backend`.
- With no radio, or with one that another program holds, the drone runs and stays
  disarmed. The 50 simulated drones of [QG-4](../specs/context.md#quality-goals)
  exchange with the ground without flying.
- The radio flies the drone that takes it first.
- To fly with neither a radio nor a person, a program needs another backend of `rc`, as
  `flight-sim-check` has ([tests](../process/tests.md#levels)).
- The program of the simulated drone opens the input devices of the laptop, which the
  container has to let it do ([setup](../process/setup.md#hardware)).
