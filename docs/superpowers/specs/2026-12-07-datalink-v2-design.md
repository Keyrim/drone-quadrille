# Design: datalink, a reliable link per hop and a ground delivery on top <!-- omit from toc -->

Read by: whoever plans or builds `datalink` on `feat/datalink-v2`, and the
owner who approves it.
Changed: while this step is designed, after the owner's approval. A work
document: the lasting design goes to the docs of
[Docs to write](#docs-to-write).

## Table of contents <!-- omit from toc -->

- [Intent](#intent)
- [Goals, non-goals, anti-goals](#goals-non-goals-anti-goals)
- [Constraints](#constraints)
- [Approaches](#approaches)
- [The layers](#the-layers)
- [Links: framing and integrity](#links-framing-and-integrity)
- [Link layer: neighbours and acknowledgement](#link-layer-neighbours-and-acknowledgement)
- [Node layer: nodes, routes, relay](#node-layer-nodes-routes-relay)
- [Ground delivery](#ground-delivery)
- [Interface of datalink](#interface-of-datalink)
- [Logs to the ground](#logs-to-the-ground)
- [Message ids](#message-ids)
- [Counters](#counters)
- [Threads and time](#threads-and-time)
- [Values](#values)
- [What carries over from feat/datalink](#what-carries-over-from-featdatalink)
- [Scope of this step](#scope-of-this-step)
- [Risks](#risks)
- [Docs to write](#docs-to-write)
- [Left to the builder](#left-to-the-builder)
- [Calls made without the owner](#calls-made-without-the-owner)

## Intent

`feat/datalink` built `datalink` with one guarantee, from end to end:
every reliable message kept, in order, without limit of time, until its
final destination acknowledges it. A review against two message layers
that run, needleless (one UART, one peer) and flexibot (CAN, UART, TCP,
ESP-NOW, any node relays), found that both do otherwise, and do it the
same way:

- a frame on a byte stream is delimited by COBS and checked by a CRC;
- each link acknowledges and retries its own frames, briefly, then gives
  up; order is not kept;
- each link knows its peers by a handshake and a heartbeat, with the
  start number of the peer and the version of the protocol;
- a component that needs more than that adds its own acknowledgement on
  top;
- one registry holds every message id;
- the layers are passive, time given as a parameter, one thread above
  them;
- a dropped frame is counted.

The owner decided to follow both where they agree, and to start again on
a new branch from `main`, carrying over what does not change
([What carries over](#what-carries-over-from-featdatalink)).

One need is not met by a link that retries: after a loss of the data link
of a few seconds, the recording of the flight has no gap
([QG-3](../../specs/context.md#quality-goals)). When the Wi-Fi drops, the
UART to the `gateway` still works: the `gateway` acknowledges, then has
nowhere to send. The owner picked a small layer on top, the **ground
delivery**, written once in `datalink` and used by `diag`, then by the
telemetry: the drone keeps what it sends to the ground until the
`backend` acknowledges it ([Approaches](#approaches)).

## Goals, non-goals, anti-goals

Goals:

- In simulation, one file on the laptop holds every log line of the
  `backend` and of each simulated `flight-controller`, as on
  `feat/datalink`.
- No log line is lost while the `backend` is not reachable, within a
  buffer of fixed size; a line lost to a full buffer is counted, and the
  count reaches the file.
- A frame damaged on a byte stream is never taken for a message.
- A node holds several links: the `gateway` holds the UART and the UDP.
- A node of another version of the protocol is refused, and the refusal
  is logged.
- Every frame dropped is counted, and the counts can be read.
- `datalink` builds for the laptop, the flight controller board and the
  Wi-Fi module, and runs and is checked on each.

Non-goals, for this step:

- the UART driver of each board, the Wi-Fi and UDP of the ESP32, the
  programs of the boards starting `datalink`;
- telemetry, `fleet`, `params`, `recorder`, `ui`;
- a routing protocol: routes are learned from the announcements, and only
  the `gateway` relays;
- two links to the same neighbour, and a failover between them, as
  flexibot has;
- messages from one drone to another.

Anti-goals, what would make this step a failure even if it works:

- a log lost with no trace;
- `datalink` knowing the messages of the components it carries
  ([R-3](../../../rules/global.md#r-3-document-what-is-used-not-who-uses));
- a `flight-controller` that sends or retries in a loop while its
  neighbour cannot be reached;
- code of the `flight-controller` that differs between `sim` and `board`
  above its transport ([QG-2](../../specs/context.md#quality-goals),
  [CPP-10](../../../rules/coding-rules/cpp.md#cpp-10-no-preprocessor-condition-on-a-node-or-a-variant));
- an allocation after start-up in code that runs on a board
  ([CPP-7](../../../rules/coding-rules/cpp.md#cpp-7-no-dynamic-allocation-on-a-board-once-started));
- code copied from needleless: it belongs to a client project. Its design
  is reused, its code is written again.

## Constraints

- Protobuf with nanopb ([ADR-0001](../../decisions/0001-protobuf-nanopb.md)).
- A timeout on a communication is on the system clock
  ([concepts](../../architecture/concepts.md#time)).
- The rules of [cpp.md](../../../rules/coding-rules/cpp.md).
- [QG-3](../../specs/context.md#quality-goals): a drone seen on the
  ground less than 2 s after its power-up; no gap in the recording after a
  loss of the link of a few seconds.
- [QG-4](../../specs/context.md#quality-goals): the `backend` knows up
  to 50 `flight-controller` and 50 `gateway`.
- The active object of [technology](../../architecture/technology.md#choices)
  is still TBD: `datalink` writes its thread and its lock for each node,
  as `time` does.

## Approaches

Where the guarantee of delivery lives:

1. **From end to end only, inside `datalink`** (`feat/datalink`). One
   guarantee for every reliable message, kept without limit of time and
   in order. Dropped: neither reference does it; a loss on the UART is
   retried from the source after 500 ms; one gap replays the whole
   stream; a command could arrive long after it was sent; it needs the
   incarnation of the streams.
2. **Per hop only, as needleless and flexibot.** Simple, proven. Alone, it
   breaks [QG-3](../../specs/context.md#quality-goals): about one second
   of lines acknowledged by the `gateway`, then dropped, at each loss of
   the Wi-Fi.
3. **Per hop in `datalink`, and a ground delivery on top for what must
   reach the `backend`.** Picked by the owner. The pattern of both
   references: the link makes each hop reliable, an application
   acknowledgement covers what needs more. Written once, in `datalink`,
   used by `diag` and the telemetry.

Set aside with it:

- **The `gateway` keeps what it relays** while the Wi-Fi is down: done by
  neither reference, and lost when the `gateway` restarts.
- **Accept the gap and amend QG-3.**

How to start: a new branch from `main`, rather than a rework of
`feat/datalink` or the IPC library of flexibot as it is (C, rules of its
own, a routing protocol not needed here, no ground delivery). Picked by
the owner.

## The layers

From the transport up. Each layer is passive: it is given the time as a
parameter, arms no timer, starts no thread, and tells the next one by a
call ([Threads and time](#threads-and-time)).

| Layer           | Does                                                                                                                      | Tells the layer above                                   |
| --------------- | ------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------- |
| Link            | One transport: UART, UDP, memory. Delivers whole, intact blocks, each from a neighbour, and sends a block to a neighbour. | A block, and its neighbour.                             |
| Framing         | On a byte stream only: COBS and a CRC16. Used by a link, inside it.                                                       | A block that passed its CRC.                            |
| Link layer      | Per neighbour of each link: handshake, heartbeat, version, acknowledgement and retry of a frame, duplicates.              | A frame received once; a neighbour up, down, restarted. |
| Node layer      | The table of the nodes, the announcements, the routes, the relay, the delivery of a message to the watch of its type.     | A message, its source; a node appeared, lost.           |
| Ground delivery | On top of the node layer: numbers, keeps and sends again what goes to the `backend`, until it acknowledges.               | A record, once, in any order.                           |

`DatalinkManager` holds the layers, the links and the thread, and is the
interface of the components ([Interface of datalink](#interface-of-datalink)).

## Links: framing and integrity

`AbsLink` stays the interface of a transport, with one change in its
contract: **a link delivers only whole, intact blocks**. How it checks
them is its own:

- **On a byte stream (UART)**: a block is sent as
  `COBS(block || CRC16) || 0x00`. The CRC is CRC-16/CCITT-FALSE
  (polynomial 0x1021, init 0xFFFF, no reflection, no final xor), over the
  block, big-endian, before COBS. The decoder takes bytes in any chunks;
  any `0x00` ends a frame, so a cut or garbage frame is dropped at the
  next delimiter, and two delimiters in a row are a resync. A frame that
  fails COBS, the CRC, or is longer than its buffer is dropped and
  counted, with no answer: the link layer retries.
- **Over UDP**: one datagram is one block, checked by the checksum of
  UDP. A datagram longer than a block is dropped and counted.
- **In memory** (`MemoryLink`, a test double): blocks as they are; a
  variant goes through the framing, to flip bits in the tests.

The framing is a piece of its own, usable by any link on a byte stream,
with its unit tests. The UART link that uses it comes with the board step.

## Link layer: neighbours and acknowledgement

A **neighbour** is the peer at the other end of a link, told apart by the
link: an address and a port over UDP, nothing on a UART. The link layer
keeps, per neighbour of each link, its state, its sending window and its
duplicates. A block of the link layer starts with a header of two bytes,
`[kind][id]`:

| Kind          | Carries                                             | Answer                                          |
| ------------- | --------------------------------------------------- | ----------------------------------------------- |
| `HELLO`       | The version of the protocol, the start number       | `HELLO_ACK`                                     |
| `HELLO_ACK`   | The version of the protocol, the start number       | None                                            |
| `DATA`        | An id, then an envelope                             | `ACK` with the same id, duplicate or not        |
| `DATA_NO_ACK` | An envelope                                         | None                                            |
| `ACK`         | The id acknowledged                                 | None                                            |
| `NACK`        | The id refused, or 0: the receiver is not connected | None; the sender fails the frame, and goes down |
| `KEEPALIVE`   | Nothing                                             | None                                            |

The **handshake**, as needleless:

- A neighbour is **down** until a `HELLO` or a `HELLO_ACK` comes from it.
  While down, the link layer sends a `HELLO` every `HELLO_PERIOD` to the
  fixed neighbour of the link, if it has one, and answers each `HELLO`.
- A `HELLO` always means a new start of the neighbour: its duplicates are
  forgotten, every frame in flight to it fails, it is **up**, and the node
  layer is told the neighbour restarted when its start number changed.
- A `HELLO` of another version of the protocol leaves the neighbour
  **incompatible**: nothing but `HELLO` is exchanged, and the node layer
  logs it once.
- A frame other than `HELLO` or `HELLO_ACK` from a neighbour that is not
  up is dropped, and answered by a `NACK`: an announcement waits for the
  handshake, and a neighbour that restarted with no fixed neighbour, as
  the `backend`, makes the other side start it again.
- A `NACK` fails the frame it names, and puts the neighbour **down**: the
  side with a fixed neighbour sends `HELLO` at once. A `NACK` does not
  refresh the neighbour.
- While up, a `KEEPALIVE` goes out after `KEEPALIVE_AFTER` with nothing
  sent to the neighbour; any frame that reaches the link layer refreshes
  it. With nothing for `NEIGHBOUR_LOST_AFTER`, the neighbour is down: its
  frames in flight fail, and the `HELLO` start again.

The **acknowledgement**, as both references:

- A `DATA` takes the next id of its neighbour, 8 bits, and a place in the
  window of its link. It is sent again every `ACK_TIMEOUT` until it is
  acknowledged, `RETRIES` times at most, then it **fails**: dropped and
  counted. A frame is never sent again once it is older than the time
  after which its receiver forgets its duplicates, so it is never
  delivered twice.
- The receiver acknowledges each `DATA` at once, then gives it up only if
  its id is not a duplicate: a bitmap of the ids just below the highest
  seen, forgotten after `NEIGHBOUR_LOST_AFTER` with no `DATA`.
- Order is not kept: a `DATA` sent again arrives after those behind it.
- An `ACK` goes before any `DATA` waiting on the link.
- A full window refuses the frame: the node layer counts it, and drops it.

Whether a message goes as `DATA` or `DATA_NO_ACK` is the delivery of its
type, `ACKED` or `NO_ACK`, fixed by the component that owns the type
([Interface of datalink](#interface-of-datalink)). The node layer sends
the announcements as `DATA_NO_ACK`, and a relayed message with the kind it
came with.

## Node layer: nodes, routes, relay

A **node** is a running program that holds `datalink`: a
`flight-controller`, a `gateway`, the `backend`. Each has a **type**, an
**identity** (a `uint64_t`), and a **start number** (a `uint32_t` drawn
at random at each start), as on `feat/datalink`:

| Node                        | Identity                                              |
| --------------------------- | ----------------------------------------------------- |
| `flight-controller` `board` | The 96-bit unique ID of the STM32, hashed to 64 bits. |
| `gateway`                   | The factory MAC address of the ESP32-C3, 48 bits.     |
| `flight-controller` `sim`   | Drawn at random at each start.                        |
| `backend`                   | Drawn at random at each start.                        |

The **envelope** of a message holds its source identity, its
destination (one node by its identity, or every node of a type), the id of
its message type, and its payload. It no longer holds the start number,
nor any sequence: those belong to the link layer and the ground delivery.

Each node **announces** itself every `ANNOUNCE_PERIOD` to each neighbour
up: its type, its start number, and its display offset or that it does
not know it. The table of the nodes, the states appeared, lost, restarted
and forgotten, and the watches of the nodes of a type, are those of
`feat/datalink`, with these changes:

- A node is lost when nothing comes from it for `LOST_AFTER`, or at once
  when the neighbour of its route is down.
- A **route** is a link and a neighbour on it.

A message to a node goes to the neighbour of its route; a message to a
type, to the neighbour of the route of each node of that type, each
neighbour once. A message to a type with no node heard is dropped and
counted. The **relay**: a node gives a message that is not for it to the
neighbour of the route of its destination, with the delivery it came
with, and an announcement to each neighbour of its other links. A message
with no route is dropped and counted. Only a node with several links
relays; the `backend`, with one link, relays nothing between drones.

## Ground delivery

What a drone sends to the `backend` and must reach it after a loss of the
link, the log lines then the telemetry, goes through the **ground
delivery**, a layer above the node layer, in `datalink`. It is the
reliable delivery of `feat/datalink`, cut down to what it is for: one
sender, one destination type, the `backend`, with one node in the system.

- The sender numbers the **records** of each message type from 1, and
  keeps each in a buffer of fixed size until the `backend` acknowledges
  it. Each record carries the start number of its sender, its number, and
  the oldest number the sender still holds.
- It sends a record when the `backend` is heard and the link layer has
  room in the window towards the route of the `backend`: it runs in the
  thread of `datalink`, and asks. So a backlog drains at the pace of the
  first hop, and a full window is normal traffic for it, not a fault. A
  record not acknowledged after `GROUND_RETRY` is sent again, alone. While
  the `backend` is lost, it sends nothing and keeps everything. A full
  buffer fails the send, and the caller decides.
- The `backend` delivers each record when it comes, in any order, as the
  hops do not keep it: a record after a gap is delivered, not dropped, so
  a retry on a hop never stalls the stream. It keeps, per start of a
  sender and message type, the number below which it has everything, and
  a bitmap of what it has above it, over `GROUND_WINDOW` records; a
  record further ahead is dropped and counted, and comes back. It
  acknowledges both, the number and the bitmap, once per
  `GROUND_ACK_PERIOD` at most when something new came, and again for a
  duplicate. The sender frees every record either covers.
- A record is acknowledged once the watch of its type took it; one no
  watch takes is not acknowledged.
- A sender that restarts starts over at the `backend`, by its new start
  number. The `backend` with no state on a sender, as one started after
  it, starts at the oldest number the sender holds: every record held is
  delivered, none is taken for a duplicate. A `backend` that restarts gets
  every record not acknowledged.
- The records are sent as `ACKED` messages: each hop already retries, so
  `GROUND_RETRY` only covers what a hop dropped, as the `gateway` when the
  Wi-Fi is down.

Gone with `feat/datalink`: the streams to a node, their incarnation, and
the reliable delivery of any message type to any destination. A component
that needs a node to answer, a command to a drone for instance, adds its
own answer and timeout, as both references do.

## Interface of datalink

As on `feat/datalink`, what a component holds is a member made at
start-up, bound to methods of its owner, and linked in lists, so nothing
is allocated:

```cpp
// Send to one node, or to every node of a type; ACKED or NO_ACK as its type says.
const SendResult result = datalink.send(Destination::everyNodeOf(NodeType::BACKEND), status);

// Receive a message type: the method gets the source and the message.
MessageWatch m_status = datalink.watchMessages<fc_Status, &Fleet::onStatus>(*this);

// Learn when the nodes of a type appear and are lost.
NodeWatch m_drones = datalink.watchNodes<&Fleet::onAppeared, &Fleet::onLost>(
    *this, NodeType::FLIGHT_CONTROLLER);

// Send to the backend, kept until it has it.
GroundSender<diag_LogLine> m_lines{datalink, storage};
const GroundSendResult kept = m_lines.send(line);

// On the backend: receive the records of a type, in order, from each drone.
GroundWatch m_received = datalink.watchGround<diag_LogLine, &LogReceiver::onLine>(*this);
```

The names and the signatures are the builder's. What is fixed:

- The delivery of a type, `ACKED` or `NO_ACK`, is set by a
  `MessageDelivery` next to the message, as on `feat/datalink`; `ACKED`
  is the default of a type with none. A type sent through the ground
  delivery needs none.
- `send()` copies the message and returns at once, from any thread, never
  from an interrupt. It returns why it fails: the message is too large,
  the destination node is not in the table, the queue is full. What
  happens on the links is counted, not returned: an `ACKED` message that
  fails on a hop is dropped.
- The method of a message watch says nothing back: a message given to it
  is already acknowledged by its hop. The method of a ground watch says
  whether it took the record, as `TakeResult` on `feat/datalink`.
- The methods are called in the thread of `datalink`, and never wait.
- `datalink` never logs while it holds a lock of its own.

## Logs to the ground

As on `feat/datalink`, with the ground delivery in place of the reliable
`send()`:

- `GroundLogSink` sends each line through a `GroundSender<diag_LogLine>`.
  A line the buffer cannot take is counted, and the count is sent before
  the next line that fits.
- The `LogReceiver` of the `backend` watches the records of `LogLine`, and
  writes each to the console and to the log file in its method, one
  `write()` per line: a line acknowledged is in the file.
- The file, its lines, the display time and the order are those of
  `feat/datalink`.

## Message ids

One file, the **registry**, holds every message id of the system, with
the component that owns it, as flexibot. It is outside `datalink`, which
carries ids without knowing them
([R-3](../../../rules/global.md#r-3-document-what-is-used-not-who-uses)).
Each `.proto` still sets the id of its message by the `msgid` option of
nanopb. A check, run with the lint scripts, fails when an id set in a
`.proto` is not in the registry with that message, or is set twice. An id
retired stays in the registry, marked retired
([R-5](../../../rules/global.md#r-5-identifiers-are-never-deleted)).

The ids 1 to 15 stay reserved to `datalink`: the announcement, the
acknowledgement of the ground delivery.

## Counters

Each layer counts what it drops, and `DatalinkManager` gives the counts
to whoever asks, as a structure read under the lock:

- per link: blocks failing COBS, the CRC or the size, blocks not taken
  because the queue of the thread is full;
- per link layer: frames failed after their retries, refused by a full
  window or by a `NACK`, duplicates, neighbours incompatible;
- per node layer: messages with no route, from a node not heard, with a
  payload that does not decode, to a type with no node;
- per ground delivery: sends refused by a full buffer, records dropped
  after a gap.

Nothing is logged per frame: anything on the laptop can send to the port
of the `backend`. TBD: whether the counts are logged at a period, or sent
to the ground with the telemetry; decided with the telemetry.

## Threads and time

The layers are passive. `DatalinkManager` runs them in the thread of its
driver, as on `feat/datalink`: `send()`, a block from a link and the time
only queue and wake the thread. Each layer, given the time, does what is
due and returns the next time it has something to do; the thread wakes at
the earliest. The drivers of the three nodes, and the lock, are those of
`feat/datalink`.

## Values

In the constants of `datalink`, on the system clock. The values of the
link layer depend on the transport, and are given to each link layer by
its program; those below are where to start.

| Value                  | Start                   | Why                                                                                              |
| ---------------------- | ----------------------- | ------------------------------------------------------------------------------------------------ |
| `ACK_TIMEOUT`          | 50 ms UART, 100 ms UDP  | Longer than a round trip on the transport.                                                       |
| `RETRIES`              | 3                       | As needleless; a frame lives `ACK_TIMEOUT` x (`RETRIES` + 1) at most.                            |
| `KEEPALIVE_AFTER`      | 100 ms UART, 500 ms UDP | Several heartbeats before `NEIGHBOUR_LOST_AFTER`.                                                |
| `NEIGHBOUR_LOST_AFTER` | 300 ms UART, 1.5 s UDP  | Longer than the life of a frame, so its duplicates are forgotten only once it cannot come again. |
| `HELLO_PERIOD`         | 50 ms UART, 250 ms UDP  | A link up again is seen at once.                                                                 |
| `ANNOUNCE_PERIOD`      | 250 ms                  | A drone seen on the ground less than 2 s after its power-up.                                     |
| `LOST_AFTER`           | 1 s                     | Several announcements.                                                                           |
| `GROUND_RETRY`         | 1 s                     | Longer than a frame lives on every hop: it only covers what a hop dropped.                       |
| `GROUND_ACK_PERIOD`    | 50 ms                   | Few acknowledgements, even with many records.                                                    |
| `GROUND_WINDOW`        | 64 records              | Above what the hops hold in flight, so a record is dropped only past a real loss.                |

The sizes, the window of a link, the table of the nodes, the buffer of the
ground delivery, are given by the program in its storage, as on
`feat/datalink`.

## What carries over from feat/datalink

Taken as they are, or nearly, by copy or cherry-pick:

- the build of nanopb, its submodule and its generator;
- `diag`: the sinks added at start-up, the file sink, the ground log
  writer, the log receiver, and their tests; the sink and the receiver
  move to the ground delivery;
- `time`: the display offset read back;
- the drivers of the three nodes, their thread and their lock, and the
  checks on the boards, with their scenario adapted;
- `UdpLink`, `MemoryLink`, `FrameQueue`, `NodeIdText`, `drawRandomNumber`;
- the table of the nodes and its states, the watches of the messages and
  of the nodes, `Destination`, `NodeType`;
- the docs changed besides `datalink`: concepts, containers, technology,
  build, setup, tests, glossary.

Written again: `DatalinkManager`, the envelope, `SendStreams` and
`ReceiveStreams` (into the ground delivery), the doc of `datalink`, and
ADR-0005. The design and the plan of `feat/datalink` stay on that branch.

## Scope of this step

- The layers, each with its unit tests, on the three presets.
- The simulation: a simulated `flight-controller` and the `backend` over
  UDP, the log lines of both in the file of the `backend`.
- A manager with two links, and the relay, proved by the unit tests over
  `MemoryLink`: three managers, the middle one relaying, with frames lost
  and a link down.
- The framing, proved by its unit tests and by a `MemoryLink` that flips
  bits.
- The registry and its check.
- The checks on the boards, as on `feat/datalink`.

## Risks

- Two `backend` on the same network would share the records, each
  acknowledging part of them. The system has one ground.
- A neighbour that restarts quicker than `NEIGHBOUR_LOST_AFTER` is seen by
  its `HELLO`, or, with no fixed neighbour, by the `NACK` its first frame
  gets: a `HELLO_ACK` lost makes it send `HELLO` again, which fails the
  frames in flight on the other side. As needleless.
- The records reach the `backend` out of order: the log file holds them in
  the order they arrived, the display time of each line sorts them.
- The ground delivery covers what goes to the `backend`. A message from
  the ground to a drone that a hop drops is lost, counted: the component
  that needs an answer asks for it.
- An id of the registry used by two `.proto` is caught by its check only
  if the check runs.
- A random identity could collide; at 64 bits and 100 nodes, the odds are
  negligible.

## Docs to write

- `docs/architecture/components/datalink.md`: the doc of the component,
  its layers, its variants, its links and their contract, its values.
- `docs/decisions/0005-the-protocol-of-datalink.md`: the options of
  [Approaches](#approaches) and the decision.
- The doc of the registry of the ids, where the registry lives.
- `diag.md`: the ground sink through the ground delivery.
- The docs carried over from `feat/datalink`.

## Left to the builder

- The names, the files and the signatures, within the rules.
- The encoding of the header of the link layer, of the envelope and of
  the records, within what this design says each holds.
- Where the registry lives, and the language of its check.
- How the thread waits for the earliest time due: a `Timeout` of `time`
  re-armed, or a tick of 10 ms at most.
- The sizes of the window and of the buffers, within the memory of each
  board.

## Calls made without the owner

- The handshake and the heartbeat at the link layer, with the version and
  the start number in the `HELLO`, apart from the announcements of the
  node layer: both references know a neighbour at the link layer, and a
  relayed announcement cannot tell whether its node is a neighbour.
- The version is checked in the `HELLO`, not in the announcement.
- No CRC added over UDP: the checksum of UDP covers it, as flexibot.
- `ACKED` as the default delivery of a type, as flexibot.
- No outcome given back for each send, as flexibot: what fails on a hop
  is counted.
- The ground delivery serves the `backend` only: a destination type with
  one node in the system.
- The ground delivery delivers out of order, with a bitmap in its
  acknowledgement: in order, every retry of a hop would stall the stream
  for `GROUND_RETRY`, as the hops do not keep order.
- The ground delivery sends only into the room of the window of the first
  hop, so a backlog drains instead of being dropped by a full window.
- A `NACK` puts the neighbour down, and a frame from a neighbour not up is
  answered by a `NACK`: else a `backend` restarted quickly, with no fixed
  neighbour, would never start the handshake again.
- The relay is built and proved in this step over `MemoryLink`, as the
  manager with several links needs it to be proved.
- The values of [Values](#values), to start from.
