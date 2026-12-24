# ADR-0008: Gazebo waits for the drone at each step <!-- omit from toc -->

Read by: anyone who changes what Gazebo and a simulated drone exchange.
Changed: never once accepted; a new ADR supersedes it.

Status: proposed
Date: 2026-12-24

## Table of contents <!-- omit from toc -->

- [Context](#context)
- [Options considered](#options-considered)
- [Decision](#decision)
- [Consequences](#consequences)

## Context

A flight in simulation is to run the loop of the drone as the board does. When
the physics of Gazebo runs on whatever the code of the drone does, a laptop that
hiccups lets it get ahead of the control loop, and the flight in simulation
differs from the flight of the drone. Gazebo must wait for the drone at each
step: the rotor speeds calculated from step k are those that the physics uses for
step k+1. It must also run with no drone, and be blocked for good by none that
crashes, stops or hangs.

## Options considered

How the two exchange a step:

- **The topics of Gazebo.** Pro: no code in Gazebo. Con: 100 to 250 µs of wait
  per step on a throwaway trial, and no order between two topics.
- **The code of the drone loaded in Gazebo.** Pro: no link. Con: a crash of the
  drone stops Gazebo.
- **A plugin of Gazebo and a Unix socket.** Pro: a drone that crashes is seen at
  once, and two Gazebo with two partitions do not mix. Con: both ends on one
  machine.
- **A plugin of Gazebo and UDP.** Pro: the one that could go between two
  machines, once it listens on more than 127.0.0.1, and with the same build at
  both ends, as the messages are structs sent as their bytes. Con: without a
  connection, a Gazebo killed between two steps is taken for a pause by the drone,
  and a drone that crashes while Gazebo is paused is seen at the next step only;
  one port, whatever the partition, so a program may join a Gazebo that is not its
  own.

The last two were built behind one interface, with the same messages, and measured
in turn on 2026-12-24, on commit `214c386`, in the conditions of
[sim](../architecture/components/sim.md#what-the-lockstep-costs):

| World      | Measure                   | Unix socket | UDP    |
| ---------- | ------------------------- | ----------- | ------ |
| No camera  | Factor flat out           | 11.2        | 10.7   |
| No camera  | Mean wait at the factor 1 | 1.8 µs      | 1.9 µs |
| No camera  | Mean wait flat out        | 5.4 µs      | 5.7 µs |
| The camera | Factor flat out           | 2.7         | 2.7    |
| The camera | Mean wait at the factor 1 | 2.6 µs      | 2.2 µs |
| The camera | Mean wait flat out        | 38 µs       | 24 µs  |

Both hold the factor 1, with and without the camera, and neither lost a sample.

## Decision

- A plugin in the model of the drone sends the sensors of each step to the
  program of the drone, and waits for its answer before the next physics
  ([sim](../architecture/components/sim.md#the-step)).
- The two exchange over the Unix socket alone, with messages that are structs sent
  as their bytes. UDP is not kept: the simulation runs on one laptop, where UDP
  brings the cons above and no speed. Its wait is shorter with the camera, by
  0.4 µs a step at the factor 1 and 14 µs flat out, for the same factor reached.
  The interface of the transport stays.

## Consequences

- A drone that is slow makes Gazebo slow, and loses no sample, up to 1 s a step,
  past which Gazebo goes on without it.
- That limit is the one rule, whatever holds the program: a breakpoint of more
  than 1 s ends its flight, and the program is to be started again.
- The plugin makes the sensors of the drone, in place of the systems of Gazebo,
  and calculates the barometer itself
  ([sim](../architecture/components/sim.md#the-simulated-sensors)).
- Gazebo and the program of a drone run on one machine.
- Gazebo loads a library of this repository, built before it starts.
- A reset of the world ends the program of the drone, whose time never goes
  back.
