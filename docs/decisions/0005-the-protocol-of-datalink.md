# ADR-0005: The protocol of `datalink` <!-- omit from toc -->

Read by: anyone who sends a message between the drone and the ground,
adds a node or a link, or changes how a message is delivered.
Changed: never once accepted; a new ADR supersedes it.

Status: proposed
Date: 2026-12-09

## Table of contents <!-- omit from toc -->

- [Context](#context)
- [Options considered](#options-considered)
  - [Where the guarantee of delivery lives](#where-the-guarantee-of-delivery-lives)
  - [Whose code](#whose-code)
  - [Where the identity of a node comes from](#where-the-identity-of-a-node-comes-from)
  - [How a node finds its neighbours](#how-a-node-finds-its-neighbours)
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
next, then what the ground sends to one drone, its commands.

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
- **On each hop, and a reliable delivery on top towards one node, any
  node**: the source keeps what must arrive until its destination
  acknowledges it, the same code on every node. Pro: the pattern of both
  references, the link makes each hop reliable and an acknowledgement on
  top covers what needs more; written once, used by `diag` towards the
  ground, then by the telemetry, and by the ground towards one drone. Con:
  two layers of acknowledgement on a reliable path; a source keeps a
  stream, with its own copy of each record, per destination it sends to at
  once.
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
  own, a routing protocol not needed here, and nothing above the hops for
  what must arrive.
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

### How a node finds its neighbours

Over UDP, the address of the ground changes with DHCP and with the
network, and the port of a node may change at each start.

- **A beacon broadcast by the link layer**: each link layer broadcasts a
  block of its own, its version and its start number, at a period; a node
  that hears the beacon of a neighbour not up greets it by the `HELLO`,
  and a beacon with another start number tells a restart. The link says
  where a broadcast goes: on a UART the one peer, over UDP the broadcast
  address of each interface. Pro: the same code on every node and every
  link; a node that appears or restarts is found within one period. Con:
  a block kind more, so a new version of the protocol; a broadcast every
  period on each link, even up.
- **The ground announces itself, in the transports**: the UDP link of the
  laptop broadcasts a datagram of its own, outside the blocks, and the
  link of the module learns the address of the ground from it. Pro: the
  link layer does not change. Con: the ground and the drones behave
  differently, and the link layer must still learn a neighbour after it
  starts: two mechanisms for one result.
- **The address of the ground in the configuration of the build**, and a
  fixed neighbour greeted by the drone. Pro: no change to `datalink`. Con:
  the address of the laptop changes with DHCP and with the network; the
  drones are not discovered, and the ground only answers.
- **A multicast group rather than a broadcast**: every node joins a group,
  and sends its beacon to it. Pro: only the nodes of the group get it.
  Con: on a laptop with a VPN, the membership is taken on the interface of
  the default route, and the laptop does not hear the module; on the
  Wi-Fi, the access point sends a multicast as a broadcast anyway, and
  some access points filter multicast.
- **mDNS**. Pro: a standard. Con: a managed component of ESP-IDF that the
  build does not fetch, and a name to resolve before the link layer
  starts.

## Decision

Each hop is reliable on its own, in the link layer of `datalink`, and a
reliable delivery on top keeps what must reach a node, any node, until
that node acknowledges it. `datalink` is written again from the main
branch, the design of both references reused. Its terms are defined in
[datalink](../architecture/components/datalink.md).

The layers, from the transport up: the link, the framing on a byte
stream, the link layer, the node layer, then the services, of which the
reliable delivery. Each is passive, given the time, and one thread per
node runs them.

The links:

- A link gives only whole, intact blocks. On a byte stream, a block is
  framed by COBS and a CRC16; over UDP, a datagram carries several
  blocks, after a format byte, each after its length, and the checksum of
  UDP is enough. A datagram whose blocks do not cut is dropped whole and
  counted: a node of another format is ignored, not taken for blocks.
- The link layer finds its neighbours by a beacon: it broadcasts its
  version and its start number at a period, on every link, and greets the
  nodes it hears. No node knows the address of another in advance, on a
  UART as over UDP.
- The link layer knows each neighbour by a handshake, with the version of
  the protocol and the start number, and keeps it by a heartbeat; a beacon
  refreshes nothing, as a broadcast does not test the path of a frame.
  The version is checked there, not in the announcements: a relayed
  announcement cannot tell whether its node is a neighbour.
- A frame from a neighbour down, or not known, is answered by a `NACK`,
  and a `NACK` puts the neighbour down and greets it: a node that
  restarted quicker than its next beacon is greeted at the first frame
  sent to it. A neighbour greeted gets no `NACK`: a `NACK` still in
  transit when it comes up would put it down again, and under load both
  ways the two sides would go down in turn. It is greeted again by its
  beacon, past the timeout of an acknowledgement, as a `HELLO` may be
  lost.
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

The reliable delivery:

- It runs above the node layer, as a service of `datalink`, which knows
  it only through a generic interface for the services. `datalink` names
  no node type: the role of a node shows only in what its components send,
  and to which node, and the next helpers of communication plug in the
  same way.
- A record goes to one node, by its identity, and is freed when that node
  acknowledges it. The component chooses the node at each send, or a
  sender bound to a node type chooses it: the first node of the type
  heard, followed when it is lost, as the `backend`; or every node of the
  type, each with its own copy, as every drone.
- The source numbers the records of each message type and destination,
  keeps each in a buffer of fixed size until its destination acknowledges
  it, and sends only while the destination is heard, into the room of the
  window of its first hop: a backlog drains instead of being dropped by a
  full window. A full buffer fails the send, and the caller decides. A
  destination that does not acknowledge fills its own buffer only.
- The destination delivers each record when it comes, in any order, and
  acknowledges a number and a bitmap of what it has above: in order, every
  retry on a hop would stall the stream, as the hops do not keep the
  order.

## Consequences

- A component that must reach a node after a loss of a link sends
  through the reliable delivery: the telemetry reuses what the logs
  prove, and a message from the ground to a drone can be reliable from
  end to end, through a reliable sender to that drone.
- A source that cannot reach its destination sends nothing in a loop: it
  keeps its records, up to its buffer, until the destination is heard
  again.
- A `gateway` that restarts loses nothing that goes through the reliable
  delivery; a destination that restarts with the same identity gets every record
  not acknowledged, and so does a new `backend`, through the sender that
  follows the first node of its type.
- An acknowledged message sent outside the reliable delivery is reliable
  on each hop only. A component that needs an answer asks for it, and
  sends again.
- A source keeps a buffer per destination it sends to at once: the node
  that sends to many, the `backend`, runs on the laptop.
- The system has one `backend`: with two, a drone would send its records
  to the first heard, and to the other only once the first is lost,
  splitting them between the two.
- How `datalink` realises the protocol:
  [datalink](../architecture/components/datalink.md).
