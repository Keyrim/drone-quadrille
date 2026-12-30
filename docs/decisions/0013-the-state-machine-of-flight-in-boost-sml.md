# ADR-0013: The state machine of `flight` in Boost.SML <!-- omit from toc -->

Read by: anyone who changes what arms or disarms the drone, or who writes a state
machine in `cpp/`.
Changed: never once accepted; a new ADR supersedes it.

Status: proposed
Date: 2026-12-30

## Table of contents <!-- omit from toc -->

- [Context](#context)
- [Options considered](#options-considered)
- [Decision](#decision)
- [Consequences](#consequences)

## Context

`flight` decides when the motors turn. Its state was two booleans: the drone is armed, and the arm
switch was seen off. What changes them was spread over the functions that take a frame and a change
of the link, so that no place showed every transition. More are to come: the other modes, the
disarming by itself and the motor cut on a crash
([debt of flight](../architecture/components/flight.md#debt)).

The code of a board allocates nothing once started, throws nothing and has no RTTI
([CPP-5](../../rules/coding-rules/cpp.md#cpp-5-no-exception-thrown),
[CPP-6](../../rules/coding-rules/cpp.md#cpp-6-no-rtti-on-a-board),
[CPP-7](../../rules/coding-rules/cpp.md#cpp-7-no-dynamic-allocation-on-a-board-once-started)).

## Options considered

- **Two booleans.** Pro: nothing to add, and the smallest. Con: the transitions are read by following
  the code, and one more boolean doubles the combinations, some of which mean nothing.
- **An `enum` and a `switch`.** Pro: the states have a name, and there is no library. Con: the
  transitions stay spread over the cases, with their conditions and what they do in between.
- **Boost.SML.** Pro: the transitions are one table, a line each, which is the code. One header, with
  no dependency, no allocation, no exception and no RTTI. Con: a library of templates to know, and
  its messages when a line does not compile. It costs the program of the board 896 bytes of flash
  and 48 bytes of RAM over the two booleans, measured on a first version.
- **Boost.MSM.** Pro: a table too. Con: it needs Boost, and RTTI.

## Decision

The arming of `flight` is a table of transitions of Boost.SML, a submodule pinned to its version
1.2.0.

## Consequences

- What arms and what disarms the drone is read in one table, the same in the code and in
  [flight](../architecture/components/flight.md#the-states).
- The table only names the conditions and what is done. The motors, the sticks and the logs are in a
  class of their own, `FlightActions`.
- The machine is a member of `FlightManager`, held by value: the header of `FlightManager` includes
  that of the library, and so does each file that includes it. To hide it would take an allocation,
  or a buffer sized by hand.
- The table is left out of clang-format, which would break its columns.
