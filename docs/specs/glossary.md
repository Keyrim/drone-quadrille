# Glossary <!-- omit from toc -->

Read by: anyone who meets a word of the specs they do not know.
Changed: when a term is added or its meaning changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Domain terms](#domain-terms)
- [Project terms](#project-terms)

## Domain terms

- **Sticks**: the radio's control sticks.
- **Pilot command**: what the pilot asks for through the sticks: roll,
  pitch, yaw, throttle.
- **Flight mode**: the way the drone turns the pilot commands into
  motion.
- **Arming**: allowing the motors to spin.
- **Emergency stop**: immediate motor cut ordered by the pilot.
- **Failsafe**: what the drone does by itself when it loses what its
  flight mode needs: another mode, or a motor cut.
- **Radio link**: what carries the sticks and the switches of the pilot's
  radio to the drone, whatever the path.
- **Data link**: what carries everything else between the drone and the
  ground: state, telemetry, parameters, flight plan.
- **Loss timeout**: time without valid information from the radio after
  which the drone considers the radio link lost.
- **Motor cap**: maximum allowed motor command, as a percentage of the
  maximum command.
- **Flight plan**: what the drone is to fly by itself, in an automatic
  flight.

## Project terms

Defined where they are introduced.

| Term              | Defined in                                                               |
| ----------------- | ------------------------------------------------------------------------ |
| Beacon            | [datalink](../architecture/components/datalink.md#the-link-layer)        |
| Display time      | [concepts](../architecture/concepts.md#time)                             |
| Ground            | [context](context.md#actors)                                             |
| Identity          | [concepts](../architecture/concepts.md#identity)                         |
| Logical clock     | [concepts](../architecture/concepts.md#time)                             |
| Parameter         | [concepts](../architecture/concepts.md#parameters)                       |
| Reliable delivery | [datalink](../architecture/components/datalink.md#the-reliable-delivery) |
| System clock      | [concepts](../architecture/concepts.md#time)                             |
| System error      | [concepts](../architecture/concepts.md#errors)                           |
