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

## Decision

- A plugin in the model of the drone sends the sensors of each step to the
  program of the drone, and waits for its answer before the next physics
  ([sim](../architecture/components/sim.md#the-step)).
- The two transports, Unix socket and UDP, are built behind one interface, with
  the same messages, structs sent as their bytes. TBD: which one stays; blocked
  by the owner's choice on
  [the measures](../architecture/components/sim.md#what-the-lockstep-costs).

## Consequences

- A drone that is slow makes Gazebo slow, and loses no sample, up to 1 s a step,
  past which Gazebo goes on without it.
- That limit is the one rule, whatever holds the program: a breakpoint of more
  than 1 s ends its flight, and the program is started again.
- The plugin makes the sensors of the drone, in place of the systems of Gazebo,
  and calculates the barometer itself
  ([sim](../architecture/components/sim.md#the-simulated-sensors)).
- Gazebo loads a library of this repository, built before it starts.
- A reset of the world ends the program of the drone, whose time never goes
  back.
