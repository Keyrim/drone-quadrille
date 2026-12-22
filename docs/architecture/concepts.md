# Cross-cutting concepts <!-- omit from toc -->

Read by: anyone who writes or reviews a piece of software of the system.
Changed: when a concern is added or its mechanism changes, after the
owner's approval.

## Table of contents <!-- omit from toc -->

- [Errors](#errors)
- [Logs](#logs)
- [Time](#time)
- [Axes](#axes)
- [Parameters](#parameters)
- [Identity](#identity)

What every piece of software handles the same way.

## Errors

A **system error** says that something in the system does not go as
planned: a sensor that fails, for example. It does not say that the system
cannot cope: the loss of the GPS is a system error, and a
[failsafe](../specs/scenarios/failsafe.md) handles it.

Each system error has a unique code. It is raised, then cleared, and is
active in between. The drone keeps the set of its active system errors and,
for each code, the number of times it was raised. Both reach the ground
live, so an error raised then cleared stays visible
([QG-3](../specs/context.md#quality-goals)).

System errors do not replace the errors that a call returns to its caller:
both exist, and they are not mixed.

## Logs

A log is a line of text with a level, which helps to understand a sequence
of events. It carries both times, the system one and the logical one
([time](#time)): the logs sort on one time base, and each one reads
against the time of what it tells.

Every log reaches the ground, wherever it is written. The software that
runs on a PC stores its logs in a file, and the ground also stores there
the logs it receives from a drone. The software that runs on the drone
stores none.

## Time

One piece of software handles time for all the others: the current time,
the timeouts and the periodic calls. It holds two clocks, and every use
names the one it means:

- the **system clock** is real time, always;
- the **logical clock** is the time of the flight: real time on the drone,
  and simulated time on the simulation platform, where it is accelerated
  or paused ([QG-2](../specs/context.md#quality-goals)).

What must go faster for a flight to be played faster uses the logical
clock. Everything else uses the system clock: a timeout on a
communication, for example.

Neither clock goes back. The system clock starts at zero when the program
starts. The logical clock starts where its source is: at zero on a board,
at the simulated time of Gazebo in simulation, which a drone started in a
running simulation finds far from zero.

The **display time** is the time shown to a person: the system time plus
the display offset, the time of Unix when the system clock was at zero.
The offset is set at most once in a run of the program: on a PC, the OS gives it at
start-up; on a board, it is zero until the ground gives it, and the times
taken before convert with it too. The display time is only shown, never
compared nor used for a timeout.

## Axes

A vector that a component gives to another, an acceleration for example, is in
the [axes of the drone](components/imu.md#the-axes), whatever the axes of the
sensor that measured it: the component that reads a sensor turns its measures.

The software calculates with the [orientation](components/imu.md#the-axes), a
quaternion. A person reads three angles, as a pilot says them, in the logs and
on the ground only, in degrees:

| Angle   | Range       | Positive                              | Zero                  |
| ------- | ----------- | ------------------------------------- | --------------------- |
| Roll    | −180 to 180 | The right side down                   | Level                 |
| Pitch   | −90 to 90   | The nose up                           | Level                 |
| Heading | 0 to 360    | Clockwise seen from above: 90 is east | The nose to the north |

With the nose near straight up or down, the roll and the heading mean little; the
quaternion does not suffer from it.

## Parameters

A **parameter** is a typed value with a default, which the pilot tunes
from the ground. Every numeric value that the specs give as a default is a
parameter.

## Identity

Each program that exchanges with the others, a `flight-controller`, a
`gateway` or the `backend`, has an **identity**: a `uint64_t`, unique
among the programs of the system, which
[datalink](components/datalink.md#nodes) carries in each message. A drone
is told apart from the others by the identity of its `flight-controller`
([QG-4](../specs/context.md#quality-goals)).

The identity comes from the hardware where there is hardware, so that a
drone keeps it from one power-up to the next with nothing stored, and is
drawn at random at each start elsewhere
([ADR-0005](../decisions/0005-the-protocol-of-datalink.md)):

| Program                     | Identity                                              |
| --------------------------- | ----------------------------------------------------- |
| `flight-controller` `board` | The 96-bit unique ID of the STM32, hashed to 64 bits. |
| `gateway`                   | The factory MAC address of the ESP32-C3, 48 bits.     |
| `flight-controller` `sim`   | Drawn at random at start: each launch is a new drone. |
| `backend`                   | Drawn at random at start: there is one.               |

The program gives its identity to `datalink`, which does not know where
it comes from.
