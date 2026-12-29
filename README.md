# Quadrille <!-- omit from toc -->

Read by: anyone who discovers the project, before any other doc.
Changed: when the aim, the way to try it or the map of the docs changes, after the owner's
approval.

Quadrille is the software of a 5-inch quad: from the drivers of its sensors to the program that
records its flights on the ground.

The aim is a drone that takes off, goes where it is told and lands, by itself. The way there
starts with a drone that is good to fly by hand. Much further away, there are several of them in
the sky, and a light show.

## Table of contents <!-- omit from toc -->

- [One code, two drones](#one-code-two-drones)
- [Try it](#try-it)
- [The real drone](#the-real-drone)
- [Find your way](#find-your-way)

## One code, two drones

The code that flies the real drone also flies a simulated one, on a PC, where
[Gazebo](https://gazebosim.org) plays the hardware and the physics. An idea is tried there first,
and a crash costs one press of Enter.

```mermaid
flowchart LR
    CODE[flight code] -->|on a board| REAL[real drone]
    CODE -->|on a PC| SIM[simulated drone]
    REAL -->|Wi-Fi| GROUND[ground, on a laptop]
    SIM -->|same messages| GROUND
```

[Containers](docs/architecture/containers.md) has the full picture: each program, where it runs,
and what it says to the others.

## Try it

No drone is needed, and no radio to begin with. [Getting started](docs/process/setup.md#getting-started)
goes from a clean machine to a devcontainer that holds every tool. In it, let the drone fly alone:

```sh
scripts/play.sh hover
```

It arms, climbs, hovers and cuts its motors, from a [file of stick moves](docs/process/sequences.md),
and the whole flight is recorded in `logs/sequences/`.

Then take the sticks. Plug in an FPV radio or an Xbox Series gamepad, and start these two, each in its
own terminal:

```sh
scripts/gazebo.sh --world flight
scripts/fly.sh
```

[Fly with the radio](docs/process/setup.md#fly-with-the-radio) says which stick does what, and how to
arm. Once the gates of `flight` are too easy, `scripts/gazebo.sh` alone lists the other worlds: a
race track, an abandoned garage, the Moon.

## The real drone

An in-house board around an STM32 flies it, and an ESP32 gives it its Wi-Fi.
[Hardware](docs/hardware/hardware.md) describes each part and the wiring.

> [!WARNING]
> Remove the propellers before you flash the board, debug it or read its logs
> ([why](docs/process/tests.md#manual-tests)). Before any flight, read
> [what the drone must have first](docs/architecture/components/flight.md#debt).

## Find your way

| You want to                             | Read                                                                                                                 |
| --------------------------------------- | -------------------------------------------------------------------------------------------------------------------- |
| Know what the drone must do, and not do | [Context](docs/specs/context.md), then the [scenarios](docs/specs/scenarios/scenarios.md) of a flight                |
| Understand how the software is cut      | [Logical components](docs/architecture/logical-components.md), then [the doc of each](docs/architecture/components/) |
| Know why it is done this way            | [The decisions](docs/decisions/)                                                                                     |
| Build, flash, debug, read the logs      | [Developer setup](docs/process/setup.md)                                                                             |
| Test a change                           | [Tests](docs/process/tests.md)                                                                                       |
| Understand a word                       | [Glossary](docs/specs/glossary.md)                                                                                   |
| Contribute                              | [The rules](rules/), [contributing](rules/contributing.md) first                                                     |
| Work with an AI assistant               | [AGENTS.md](AGENTS.md)                                                                                               |
