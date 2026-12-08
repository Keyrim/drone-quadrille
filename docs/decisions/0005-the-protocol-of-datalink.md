# ADR-0005: The protocol of `datalink` <!-- omit from toc -->

Read by: anyone who sends a message between the drone and the ground,
adds a node or a link, or changes how a message is delivered.
Changed: never once accepted; a new ADR supersedes it.

Status: proposed
Date: 2026-12-08

## Table of contents <!-- omit from toc -->

- [Context](#context)
- [Options considered](#options-considered)
  - [Where the guarantee of delivery lives](#where-the-guarantee-of-delivery-lives)
  - [Whose code](#whose-code)
  - [Where the identity of a node comes from](#where-the-identity-of-a-node-comes-from)
- [Decision](#decision)
- [Consequences](#consequences)

## Context

`datalink` carries what the drone and the ground exchange
([logical components](../architecture/logical-components.md#components)):
between the `flight-controller`, the `gateway` and the `backend`, over the
UART of the drone and UDP on the Wi-Fi network, and in simulation over UDP
on the laptop ([containers](../architecture/containers.md)). Its first
messages are the logs, which all reach the ground
([concepts](../architecture/concepts.md#logs)), and none of which may be
lost with no trace while the ground cannot be reached. The telemetry comes
next.

After a loss of the data link of a few seconds, the recording of the
flight has no gap, and a drone is seen on the ground less than 2 s after
its power-up ([QG-3](../specs/context.md#quality-goals)). The ground knows
up to 50 drones at a time
([QG-4](../specs/context.md#quality-goals)). On a board, nothing is
allocated once started
([CPP-7](../../rules/coding-rules/cpp.md#cpp-7-no-dynamic-allocation-on-a-board-once-started)).
When the Wi-Fi drops, the UART to the `gateway` still works: the `gateway`
can acknowledge a frame of the drone, then have nowhere to send it.

A first version kept every reliable message from end to end, in order,
with no limit of time. Two message layers that run, one with a single
UART and a single peer, the other over CAN, UART, TCP and ESP-NOW with
any node relaying, both do otherwise, and the same way: a frame on a byte
stream is delimited by COBS and checked by a CRC; each link acknowledges
and retries its own frames, briefly, then gives up, with no order kept;
each link knows its peers by a handshake and a heartbeat that carry the
version of the protocol and the start number of the peer; a component
that needs more adds its own acknowledgement on top; one registry holds
every message id; the layers are passive, under one thread; a frame
dropped is counted.

## Options considered

### Where the guarantee of delivery lives

- **From end to end only, in `datalink`**: one guarantee for every
  reliable message, kept with no limit of time, in order, until its final
  destination acknowledges it. Pro: one guarantee, for any message to any
  node. Con: neither reference does it; a frame lost on the UART is sent
  again from its source, over every hop; one gap replays the whole
  stream; a command may arrive long after it was sent; a stream dropped
  then made again needs an incarnation of its own.
- **On each hop only**: each link acknowledges and retries its frames.
  Pro: simple, proven by both references. Con: alone, it misses QG-3:
  about a second of lines, acknowledged by the `gateway`, is dropped at
  each loss of the Wi-Fi.
- **On each hop, and a ground delivery on top for what must reach the
  `backend`**: the drone keeps what it sends to the ground until the
  `backend` acknowledges it. Pro: the pattern of both references, the link
  makes each hop reliable and an acknowledgement on top covers what needs
  more; written once, used by `diag`, then by the telemetry. Con: two
  layers of acknowledgement on the way to the ground; what goes elsewhere
  is reliable on each hop only.
- **The `gateway` keeps what it relays** while its next hop is down. Pro:
  the drone keeps nothing more. Con: done by neither reference; lost when
  the `gateway` restarts; the memory of the Wi-Fi module holds the backlog
  of the drone.
- **Accept the gap, and amend QG-3.** Pro: nothing more to write. Con: the
  recording of a flight has a gap at each loss of the Wi-Fi.

### Whose code

- **Rework the first version.** Pro: its code and its tests exist. Con:
  its streams from end to end, their incarnation and their envelope run
  through each of its pieces.
- **Take the message layer of the reference with several links as it
  is.** Pro: proven, with the relay. Con: written in C, with rules of its
  own, a routing protocol not needed here, and no ground delivery.
- **Write it again from the main branch, the design of both references
  reused**, carrying over what does not change: the drivers, the links,
  the table of the nodes, the watches. Pro: one design, written to the
  rules of the project. Con: the layers are written again. The code of
  the reference with one UART belongs to a client project, and is not
  copied.

### Where the identity of a node comes from

- **Drawn at random at each start.** Pro: nothing to read nor to keep.
  Con: a real drone is a new drone at each battery.
- **Drawn once, then kept in the flash.** Pro: stable. Con: needs
  `params` to keep it.
- **Read from the chip.** Pro: as stable, with nothing stored. Con: a
  program with no chip of its own, a simulated drone or the `backend`,
  still draws one.

## Decision

Each hop is reliable on its own, in the link layer of `datalink`, and a
ground delivery on top keeps what must reach the `backend`. `datalink`
is written again from the main branch, the design of both references
reused. Its terms are defined in
[datalink](../architecture/components/datalink.md).

The layers, from the transport up: the link, the framing on a byte
stream, the link layer, the node layer, the ground delivery. Each is
passive, given the time, and one thread per node runs them.

The links:

- A link gives only whole, intact blocks. On a byte stream, a block is
  framed by COBS and a CRC16; over UDP, one datagram is one block, and
  the checksum of UDP is enough.
- The link layer knows each neighbour by a handshake, with the version of
  the protocol and the start number, and keeps it by a heartbeat. The
  version is checked there, not in the announcements: a relayed
  announcement cannot tell whether its node is a neighbour.
- A frame from a neighbour not up is answered by a `NACK`, and a `NACK`
  puts the neighbour down: else a `backend` restarted quickly, with no
  fixed neighbour, would never be greeted again.
- A frame is acknowledged and sent again on its hop, a few times, then
  dropped and counted. Order is not kept.

Addressing:

- Each node has a type, an identity, read from its chip where it has one
  and drawn at random at each start elsewhere
  ([concepts](../architecture/concepts.md#identity)), and a start number,
  drawn at random at each start, which tells a restart apart.
- A message goes to one node, by its identity, or to every node of a type:
  a drone sends to the `backend` whatever its identity, which changes at
  each start of the `backend`.
- Each node announces itself to its neighbours at a fixed period. A node
  relays a message for another along the route of its destination, and an
  announcement to each of its other neighbours: only the `gateway`, the
  one node with several links. The `backend` relays nothing between
  drones: nothing needs it, and 50 drones would make 50 x 50
  announcements.
- A message type belongs to the component that defines it, with an id of
  its own in one registry of every id; `datalink` carries its payload as
  bytes. Its delivery, acknowledged on each hop or not, is fixed for the
  type rather than chosen at each send, acknowledged by default. What
  fails on a hop is counted, not given back to the sender.

The ground delivery:

- It serves one destination, the `backend`, of which the system has one.
- The drone numbers the records of each message type, keeps each in a
  buffer of fixed size until the `backend` acknowledges it, and sends
  only while the `backend` is heard, into the room of the window of its
  first hop: a backlog drains instead of being dropped by a full window. A
  full buffer fails the send, and the caller decides.
- The `backend` delivers each record when it comes, in any order, and
  acknowledges a number and a bitmap of what it has above: in order, every
  retry on a hop would stall the stream, as the hops do not keep the
  order.

## Consequences

- A component that must reach the ground after a loss of the link sends
  through the ground delivery, and the telemetry reuses what the logs
  prove.
- A drone that cannot reach the ground sends nothing in a loop: it keeps
  its records, up to its buffer, until the `backend` is heard again.
- A `gateway` that restarts loses nothing that goes to the ground; a
  `backend` that restarts gets every record not acknowledged.
- A message from the ground to a drone, or any acknowledged message
  through the `gateway`, is reliable on each hop only: a component that
  needs an answer asks for it, and sends again.
- The system has one `backend`: two would share the records, each
  acknowledging part of them.
- How `datalink` realises the protocol:
  [datalink](../architecture/components/datalink.md).
