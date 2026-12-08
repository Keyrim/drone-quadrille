# Design: datalink, a reliable delivery to any node, as a service of the manager <!-- omit from toc -->

Read by: whoever plans or builds the reliable delivery of `datalink` on
`feat/datalink-v2`, and the owner who approves it.
Changed: while this step is designed, after the owner's approval. A work
document: the lasting design goes to the docs of
[Docs to update](#docs-to-update).

## Table of contents <!-- omit from toc -->

- [Intent](#intent)
- [Goals, non-goals, anti-goals](#goals-non-goals-anti-goals)
- [Constraints](#constraints)
- [Approaches](#approaches)
- [What changes, in short](#what-changes-in-short)
- [The service hook of the manager](#the-service-hook-of-the-manager)
- [The reliable sender](#the-reliable-sender)
- [The senders bound to a node type](#the-senders-bound-to-a-node-type)
- [The reliable receiver](#the-reliable-receiver)
- [On the wire](#on-the-wire)
- [Memory](#memory)
- [Counters](#counters)
- [The logs to the ground, after the change](#the-logs-to-the-ground-after-the-change)
- [What is removed](#what-is-removed)
- [Tests](#tests)
- [Docs to update](#docs-to-update)
- [Left to the builder](#left-to-the-builder)
- [Calls made without the owner](#calls-made-without-the-owner)

## Intent

`feat/datalink-v2` makes each hop reliable, and adds on top a **ground
delivery**: a drone keeps what it sends to the `backend` until the
`backend` acknowledges it
([datalink](../../architecture/components/datalink.md#the-ground-delivery),
[ADR-0005](../../decisions/0005-the-protocol-of-datalink.md)). It serves
one destination, the `backend`, and `DatalinkManager` knows it: six places
of the manager test `NodeType::BACKEND` (the destination of the records,
"a backend is heard", the records sent again when a backend appears, the
receiver run only on a backend, the acknowledgement taken only from a
backend, the room of the window towards a backend).

The owner wants two things changed, in this branch, before it is merged:

- **What a node manages must not depend on its role.** A manager on a
  drone, a `gateway` or the `backend` does the same work. The role of a
  node shows only in what its program and its components choose to do.
- **The delivery with no loss becomes a helper any component reuses**,
  towards any node: the drone to the ground, as today, and the ground to
  a precise drone, by its identity, which the system will need for its
  commands. It is the first of several helpers of communication that
  components will reuse; the manager must welcome the next ones without
  knowing them.

The owner keeps the delivery as it is otherwise: each record is delivered
once, in any order, kept until its destination acknowledges it, sent only
into the room of the window of the first hop.

## Goals, non-goals, anti-goals

Goals:

- A `ReliableSender<T>` and a `ReliableReceiver`, for any message type `T`
  of nanopb with an id of the registry, usable on every node.
- A record goes to **one node**, and is freed when that node acknowledges
  it.
- The destination is given **at each send**, by node identity; the sender
  holds one stream per destination.
- Two senders bound to a node type, on top of the sender: **ONE** (the
  first node of the type heard, followed when it changes: the `backend`)
  and **EACH** (every node of the type heard: "every drone").
- `DatalinkManager` holds no code of the reliable delivery, and no test of
  a node type; it offers a generic hook to the services above the node
  layer.
- The logs to the ground go through it, with the guarantees of today:
  [QG-3](../../specs/context.md#quality-goals) holds, a `backend` that
  restarts gets every record not acknowledged, a `gateway` that restarts
  loses nothing that goes to the ground.

Non-goals:

- Order. Records are delivered in any order, as today: in order, every
  retry on a hop would stall the stream
  ([ADR-0005](../../decisions/0005-the-protocol-of-datalink.md)). An
  ordered delivery is another helper, later.
- One payload shared in memory by several streams. Each stream keeps its
  own copy ([Approaches](#approaches)).
- One record acknowledged by several nodes. A record has one destination.
- Other helpers (request and answer, ordered stream). Only the hook that
  will carry them is designed here.
- The open points of the relay and of `send()` (hold a block while the
  next hop is full, back-pressure at the origin, count of hops): they stay
  as written in [datalink](../../architecture/components/datalink.md#risks).

Anti-goals, a failure even if it works:

- `NodeType::BACKEND`, or any node type, tested in `DatalinkManager`, or in
  the base sender and the receiver.
- One destination that does not acknowledge blocks the others: its
  stream fills, the other streams go on.
- A record delivered twice to a component, or a record held by a sender
  that its destination never gets while the destination is heard.
- An allocation once started (CPP-7), or a lock held while a method of a
  component runs.

## Constraints

- [CPP-16](../../../rules/coding-rules/cpp.md#cpp-16-an-interface-holds-no-state):
  a class inherits at most one class that is not an interface. A
  component manager already inherits `AbsManager`: it cannot inherit a
  stateful sender or receiver, let alone two. Senders and receivers are
  **members** of their component.
- [CPP-7](../../../rules/coding-rules/cpp.md#cpp-7-no-dynamic-allocation-on-a-board-once-started),
  [CPP-14](../../../rules/coding-rules/cpp.md#cpp-14-a-dependency-is-injected-by-reference),
  [CPP-15](../../../rules/coding-rules/cpp.md#cpp-15-a-failure-is-returned-as-an-enum-starting-at-ok),
  [CPP-17](../../../rules/coding-rules/cpp.md#cpp-17-one-class-per-file),
  CPP-6 (no RTTI on a board).
- The thread and the lock of `datalink` stay as written in
  [datalink](../../architecture/components/datalink.md#the-thread-and-the-lock):
  the thread holds the lock while it runs the layers, and releases it
  around each call out of `datalink`. A log of `datalink` must still be
  able to go back into a sender of the same manager.
- [ADR-0005](../../decisions/0005-the-protocol-of-datalink.md) is still
  `proposed`: it is amended in this branch, not superseded.
- Every piece of the branch is updated in the same branch: the doc, the
  ADR, the tests, the board scenario, the checks of the boards, the two
  programs ([AGENTS.md](../../../AGENTS.md#code-work)).

## Approaches

How the manager welcomes the reliable delivery:

- **A. Generalise in place.** The manager keeps the code of the delivery,
  with no `BACKEND`, and routes records and acknowledgements by source and
  type to the senders and receivers linked in it. The smallest change.
  But the manager still knows this helper, and each next helper adds code
  to it.
- **B. A generic hook in the manager.** The manager knows only an
  interface of a service above the node layer: the messages of its ids,
  the nodes that appear, are lost or forgotten, a call at each turn of
  the thread; and it gives the service a port to send, to ask the room
  towards a node, and to call out with the lock released. The reliable
  delivery is the first service; the next ones plug in the same way. The
  cost: the contract of the hook, the lock above all, must be right.
- **C. On the public API only** (`send`, `watchMessages`, `watchNodes`).
  The manager hardly changes. But the service loses the thread of
  `datalink` (its retries need a timer of their own), it does not see the
  room of the window (a backlog is dropped instead of drained), and the
  records and their acknowledgements become ids of a component.

**Chosen: B**, by the owner, as the only one that keeps the manager
unaware of both the role of its node and of the helpers above it, without
losing what C loses.

How a component uses a sender or a receiver: a **member** per message
type, and the receiver given the **method** to call, as
`watchMessages<TMessage, Method>()` does today. Inheriting an interface
per type was considered and dropped: the member is needed anyway, since
it holds the state of the streams, and the interface added a second
declaration per type and one overloaded method name.

How the payloads are kept: **one copy per stream**. A payload shared by
the streams of several destinations, each with its own logic, saves memory
on average, but on a board the memory is reserved for the worst case:
each destination stuck on its own payloads, which is N copies again,
unless one destination may block the others. And the only node that sends
to several destinations is the `backend`, on a laptop. The records of a
stream stay behind its own type, so that a shared store with quotas can
come later without changing the API.

## What changes, in short

```mermaid
flowchart TB
  subgraph Component["A component (member objects)"]
    S["ReliableSender&lt;T&gt; / OneOfTypeSender&lt;T&gt; / EachOfTypeSender&lt;T&gt;"]
    R["ReliableReceiver (calls Owner::method)"]
  end
  subgraph Manager["DatalinkManager"]
    H["AbsDatalinkService list"]
    P["DatalinkServicePort: send, roomTowards, heard, unlocked call, lock + wake"]
    NL["NodeLayer"]
  end
  S -- "links itself as a service" --> H
  R -- "links itself as a service" --> H
  H -- "onMessage, onNode..., process" --> S
  H -- "onMessage, onNode..., process" --> R
  S -- "uses" --> P
  R -- "uses" --> P
  P --> NL
```

| Today | After |
| --- | --- |
| `GroundSender<T>`, `GroundSenderBase`, `GroundStream` | `ReliableSender<T>`, holding streams `ReliableStream`, one per destination |
| `GroundWatch`, `watchGround<T, Method>()` | `ReliableReceiver`, made by `receiveReliable<T, Method>()`, holding `ReliableReceiveStreams` |
| `GroundReceiveStreams` in the manager, run on a backend only | `ReliableReceiveStreams` in each receiver, on any node |
| Destination `EveryNodeOf(BACKEND)`, written in the manager | A `NodeId` per send; ONE and EACH on top choose it from a node type |
| `GroundRecord`, `GroundAck`, `GROUND_*` | `ReliableRecord`, `ReliableAck`, `RELIABLE_*`: same fields, same values |

## The service hook of the manager

An interface, `AbsDatalinkService` (CPP-16), for what runs above the node
layer, in the thread of `datalink`:

- `onMessage(NodeId source, std::uint32_t messageId, std::span<const std::uint8_t> payload, now) -> bool`:
  a message of an id reserved to `datalink`, other than the announcement;
  `true` when the service took it. The manager offers it to each service
  in the order they were linked, until one takes it, and counts it as not
  taken otherwise (the debt of today's uncounted drops is not widened).
- `onNodeAppeared(NodeId, NodeType)`, `onNodeLost(NodeId, NodeType)`,
  `onNodeForgotten(NodeId)`: what the node layer tells the manager. A
  restart is told, as today, as lost then appeared.
- `process(now)`: once per turn of the thread, where `runGroundSenders()`
  and the acknowledgements of the backend run today: after the messages
  sent are given to the node layer, before `process()` of each layer.
- `claim() -> ServiceClaim`: a kind and a message id the manager compares,
  without reading them, to refuse a second service of the same claim. The
  kinds are an enum of `datalink` (reliable sender, reliable receiver);
  this replaces the check of a second `GroundSender` or `GroundWatch` of a
  type, with no RTTI.

The manager calls them with its lock held. A service never calls a
component with the lock held.

What the manager gives each service, `DatalinkServicePort` (an interface
the manager implements, given to the service when it links itself):

- `send(Destination, messageId, Delivery, payload, now) -> SendResult`:
  straight to the node layer, in the thread, as `sendRecord()` does today.
- `hasRoomTowards(NodeId) -> bool`: the room of the window of the first
  hop towards a node, along its route. The node layer has it only towards
  a type today; it gains it towards a node.
- `isHeard(NodeId) -> bool`, `typeOf(NodeId)`, and a walk of the nodes
  heard of a type: what the senders bound to a type need.
- `callUnlocked(callable)`: runs a call out of `datalink` with the lock
  released, as the watches are called today (`DriverUnlock`).
- From any thread, for what a component pushes: run a callable under the
  lock, then wake the thread (what `pushGround()` does today).

A service is a member of its component, linked in the manager at its
construction and unlinked at its destruction, as the watches and the
senders are today, with the same rules: made once the manager is started,
never copied nor moved, not destroyed while the manager runs.

## The reliable sender

`ReliableSender<T>`: a member of its component, made with the manager and
its memory ([Memory](#memory)). One per message type on a node: a second
one of the same type is refused by its claim, logged, and every send of
it fails.

- `send(NodeId destination, const T &message) -> ReliableSendResult`:
  encodes the message once, finds the stream of the destination, or opens
  a free one for it, and keeps the record there. It only queues: the
  thread sends. Fails with `TOO_LARGE`, `UNKNOWN_NODE` (the destination is
  not in the table of the nodes, as `DatalinkManager::send()` answers: a
  stream opened for it could never be freed), `NO_STREAM` (no stream free
  for a new destination) or `FULL` (the stream of the destination has no
  slot); each counted. A destination lost but still in the table is
  valid: its stream keeps the record until it is heard again. The caller
  decides; nothing is logged, for the reason of today (CPP-18 not
  followed, as written in
  [datalink](../../architecture/components/datalink.md#rules-not-followed)).
- A **stream** is today's `GroundStream` with a target: it numbers its
  records one after the other, keeps each in a slot until the target
  acknowledges it,
  offers the due records oldest first into the room of the window towards
  its target, never `RELIABLE_WINDOW` or more past the oldest held.
- The target **heard**: due records go. **Lost**: the stream keeps all and
  sends nothing. **Appeared**, the first time or again, restarted or not:
  every record held is due at once (today's `onBackendAppeared()`).
- The target **forgotten** from the table: its records are dropped,
  counted, and the stream is free again. Without this, a dead destination
  would hold its stream for ever.
- A stream opened for a destination starts its numbers above every
  number the sender has used in this run, in any of its streams (a
  counter of the sender). The two ends forget each other apart: a sender
  that forgot its destination and opens a stream for it again must not
  start below what the receiver still holds as taken, or its records
  would be taken for duplicates. The receiver moves its stream up to the
  oldest record held, as today; nothing changes on the wire.
- An acknowledgement from a node frees the records it covers in the
  stream whose target is that node, if its start number is the one of
  this node.
- A stream may be **re-targeted** to another node (protected, for the
  senders bound to a type): every record held is due at once to the new
  target, whose receiver starts its stream right below the oldest record
  held, as today when a `backend` restarts.

## The senders bound to a node type

Two classes that inherit `ReliableSender<T>` (one stateful base, as
CPP-16 allows), whose `send(const T &message)` takes no destination: they
watch a node type, through the node events of their service, and choose
the targets.

- **`OneOfTypeSender<T>`** (mode ONE), the delivery to the ground: one
  stream. Its target is the first node of the type heard. While the
  target is heard, it stays. When it is lost and another node of the type
  is heard, the stream is re-targeted to it; when a node of the type
  appears and the stream has none, it becomes the target. With no node of
  the type heard, records are kept, up to the slots, and go when one
  appears. So a `backend` that restarts with a new identity gets every
  record not acknowledged: the old one is lost after `LOST_AFTER`, the new
  one becomes the target. Its target **forgotten** from the table, as on a
  drone whose table is full when a new `backend` appears, does not drop
  its records, unlike the base sender: the stream only loses its target,
  and keeps every record for the next node of the type.
- **`EachOfTypeSender<T>`** (mode EACH), "every drone": a stream per node
  of the type heard, opened when it appears, freed when it is forgotten.
  A send keeps the record in each open stream, each with its own copy and
  its own number; a destination that does not acknowledge fills its own
  stream only. A send reaches every node of the type in the table at the
  time of the send, lost ones included: a drone behind a Wi-Fi cut of a
  few seconds gets the record when it is heard again. A node that appears
  later does not get the records sent before. Its
  result says how many streams took it and how many refused it.

A component that needs something finer uses `ReliableSender<T>` and
chooses the destination of each send itself.

## The reliable receiver

`ReliableReceiver`, made by
`DatalinkManager::receiveReliable<T, &Owner::method>(owner, memory)`, as
`watchMessages()` makes a `MessageWatch` today; a member of its
component. One per message type on a node: a second one is refused by its
claim.

- The method: `TakeResult method(NodeId source, const T &message)`,
  called in the thread of `datalink`, with no lock held, once per record.
  `OK`: taken, acknowledged, never given again. `NO_ROOM`: not
  acknowledged, it comes again after `RELIABLE_RETRY`.
- It holds today's `GroundReceiveStreams` for its type alone: one stream
  per start of a sender, the number below which everything is taken and a
  bitmap of the `RELIABLE_WINDOW` records above. Same rules as today: a
  record too far is dropped and comes again; a record that does not
  decode is counted and taken all the same; a stream moves up to the
  oldest record its sender holds, never back; a record of another start
  of its sender replaces the stream.
- It acknowledges at most once per `RELIABLE_ACK_PERIOD` per stream, and
  again for a duplicate, by a `ReliableAck` to the node that sent the
  record.
- A stream is forgotten when its sender is forgotten from the table, not
  when it is lost.

## On the wire

Nothing changes on the wire but the names and the destination:

- `datalink.GroundRecord` becomes `datalink.ReliableRecord`, id 2, and
  `datalink.GroundAck` becomes `datalink.ReliableAck`, id 3, same fields.
  The registry of the ids follows.
- A record goes to `ToNode(target)` instead of `EveryNodeOf(BACKEND)`; an
  acknowledgement already goes to `ToNode(source)`.
- `GROUND_RETRY`, `GROUND_ACK_PERIOD`, `GROUND_WINDOW` and
  `GROUND_PAYLOAD_SIZE` become `RELIABLE_*`, same values.
- `PROTOCOL_VERSION` stays 1: nothing of this protocol has run outside
  this branch.

## Memory

The manager no longer holds the streams of the delivery received:
`DatalinkStorage::groundReceivers` and the `GROUND_RECEIVERS` parameter of
`DatalinkBuffers` go. Each sender and receiver is given its memory by its
owner, held by value in a buffer class sized by template parameters, as
`DatalinkBuffers` does:

- a sender: `STREAMS` streams of `SLOTS` records each (ONE: 1 stream; a
  `backend` sending to every drone: up to its nodes);
- a receiver: `STREAMS` streams, one per sender node that may send to it
  (the `backend` receiving logs: the nodes of its table).

The program of each node holds the sizes, as it holds those of
`DatalinkBuffers` today. A record held stays about 216 bytes on the
flight controller board.

## Counters

What each sender and receiver dropped or refused moves from the manager
to `counters()` of each of them: the manager no longer knows them. The
counts keep their meaning (`refusedFull`, `droppedTooFar`, `receiversFull`
become per sender or per receiver), plus the records dropped with a
forgotten target. `DatalinkCounters` keeps the transports, the queues,
the link layers, the node layer and the messages no service took.

## The logs to the ground, after the change

- `GroundLogSink` of `diag` holds a `OneOfTypeSender<diag_LogLine>` on
  `NodeType::BACKEND`: the role shows in `diag`, the component that wants
  its lines on the ground, not in `datalink`.
- `LogReceiver` of `diag` holds a `ReliableReceiver` of `diag_LogLine`,
  with the memory of the nodes of the table of the `backend`.
- The board scenario sends its records and its logs the same way, and
  still proves every message arrives once, one frame in ten damaged, half
  of the records while the hop to the ground is down 2 s.

## What is removed

`GroundSender`, `GroundSenderBase`, `GroundWatch`, `watchGround()`,
`GroundStream`, `GroundReceiveStreams` (their logic moves into the
reliable classes), the members and the methods of the manager that ran
them (`m_groundReceivers`, `m_firstSender`, `m_firstGroundWatch`,
`runGroundSenders()`, `sendRecord()`, `sendGroundAck()`,
`onGroundRecord()`, `onGroundAck()`, `backendHeard()`, the
`BACKEND` branch of `onAppeared()`), and the ground part of
`DatalinkCounters`.

## Tests

The tests of today's ground delivery are ported, with the same scenarios,
and these are added:

- The `backend` sends to one drone by its identity, through the `gateway`,
  the Wi-Fi down 2 s in the middle: every record arrives once.
- ONE: the `backend` restarts with a new identity; every record not
  acknowledged reaches the new one.
- EACH: three drones, one stops acknowledging; the two others get every
  record, and the third one's stream fills alone.
- A target forgotten from the table: its stream is freed, its records
  counted as dropped; opened again for the same node, which still holds
  its old stream, its new records are delivered, not taken for
  duplicates.
- ONE on a drone whose table is full: the `backend` restarts with a new
  identity, the old one is forgotten before the new one appears; no record
  is dropped.
- EACH while one drone is lost but not forgotten: the record sent during
  the cut reaches it when it is heard again.
- A send to a node not in the table answers `UNKNOWN_NODE`.
- A second sender or receiver of the same type is refused.
- A service whose method uses the manager, and a log of `datalink` that
  goes back into a sender, deadlock nothing.
- `DatalinkManager` holds no node type: a check that its sources name no
  `NodeType::` value but in the node watches (a grep in a lint script, or
  a review point, to the builder).

The board scenario runs on both boards, and the stacks of the task of
`datalink` are measured again: the doc gives them, and the deepest chain
changes.

## Docs to update

- [datalink](../../architecture/components/datalink.md): the code of the
  component, "The ground delivery" becomes "The reliable delivery", the
  service hook, the counters, the memory, the values, the board scenario,
  the risks (an `ACKED` message is still reliable per hop only; a
  component that needs more uses the reliable sender, now towards any
  node).
- [ADR-0005](../../decisions/0005-the-protocol-of-datalink.md): the
  decision and its consequences, from a ground delivery for the `backend`
  to a reliable delivery towards one node, any node.
- [diag](../../architecture/components/diag.md), the
  [glossary](../../specs/glossary.md), the registry of the ids, and every
  doc that names the ground delivery.

## Left to the builder

- The names, if better ones fit the code: `ReliableSender`,
  `OneOfTypeSender`, `EachOfTypeSender`, `ReliableReceiver`,
  `ReliableStream`, `ReliableReceiveStreams`, `AbsDatalinkService`,
  `DatalinkServicePort`, `ServiceClaim`.
- The exact signatures of the hook and the port, as long as no node type
  appears in the manager and no component is called with the lock held.
- Whether a receiver decodes the record itself, each receiver of the
  node in turn, or the manager hands the services a decoded view: the
  records are few, a decode per receiver is acceptable.
- The order of the commits, and whether the ground classes are renamed
  then generalised, or written again next to them then removed.

## Calls made without the owner

- `onMessage()` of the hook offers a message to each service until one
  takes it, rather than a table of ids per service.
- A second service of the same claim is refused, as a second sender or
  watch of a type is today.
- A target forgotten drops its records, counted, except for ONE, which
  keeps them for the next node of the type.
- A send to a node not in the table is refused (`UNKNOWN_NODE`); to a
  node lost but in the table, it is kept.
- A new stream starts its numbers above every number its sender used in
  the run, so that a destination that kept its old stream takes the new
  records.
- EACH reaches the nodes of the type in the table at the time of the
  send, lost ones included; it does not replay records to a node that
  appears later.
- ONE keeps its target until it is lost, even if another node of the type
  appears first: a new `backend` waits at most `LOST_AFTER` before it is
  the target.
- The constants and the messages are renamed `RELIABLE_*` and
  `Reliable*`; the values and the ids do not change, nor
  `PROTOCOL_VERSION`.
- The counters move from the manager to each sender and receiver.
