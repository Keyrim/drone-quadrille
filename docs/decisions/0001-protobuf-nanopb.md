# ADR-0001: Protobuf with nanopb for what the drone and the ground exchange <!-- omit from toc -->

Read by: anyone who defines, encodes or decodes what the drone and the
ground exchange.
Changed: never once accepted; a new ADR supersedes it.

Status: accepted
Date: 2026-11-28

## Table of contents <!-- omit from toc -->

- [Context](#context)
- [Options considered](#options-considered)
- [Decision](#decision)
- [Consequences](#consequences)

## Context

What the drone and the ground exchange needs a single source of
definitions, usable on the flight controller board without dynamic
allocation, on the Wi-Fi module and on the laptop, with a compact encoding.

## Options considered

- **Hand-made packed C structs.** Pro: no dependency. Con: no schema
  evolution, and endianness and alignment handled by hand.
- **CBOR or MessagePack.** Pro: compact, no schema to maintain. Con: with
  no schema, the two ends drift apart.
- **Protobuf with nanopb.** Pro: the `.proto` files are the single source
  of definitions, and nanopb needs no heap and bounds every size. Con: a
  code generator in the build.

## Decision

Protobuf. nanopb in all the C++ code, on the laptop too, for a single code
path.

## Consequences

- The nanopb generator enters the build of the C++ code.
- Each message has a maximum size known at compile time.
- Adding a field does not break the other end.
