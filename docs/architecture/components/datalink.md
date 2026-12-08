# datalink <!-- omit from toc -->

Read by: anyone who sends or receives a message between the drone and the
ground, who adds a link, or who ports `datalink` to a node.
Changed: when the realisation of `datalink`, or the contract of its
links, changes, after the owner's approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
- [Nodes](#nodes)
- [Variants](#variants)
- [Inside](#inside)
  - [The layers](#the-layers)
  - [The link layer](#the-link-layer)
  - [The node layer](#the-node-layer)
  - [The ground delivery](#the-ground-delivery)
  - [The counters](#the-counters)
  - [The thread and the lock](#the-thread-and-the-lock)
  - [The memory](#the-memory)
  - [The values](#the-values)
- [Links](#links)
  - [The transports](#the-transports)
  - [The blocks of the link layer](#the-blocks-of-the-link-layer)
  - [The envelope and the ids](#the-envelope-and-the-ids)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)
- [Debt](#debt)

## Code

[`cpp/lib/datalink`](../../../cpp/lib/datalink): the messages between the
nodes of the system. A component uses it through `DatalinkManager`
([datalink_manager.hpp](../../../cpp/lib/datalink/include/datalink/services/datalink_manager.hpp)):

- `send()`, to one node or to every node of a type;
- the watch of a message type, and the watch of the nodes of a type;
- on a drone, a `GroundSender` of a message type, which keeps each
  message until the `backend` has it
  ([ground_sender.hpp](../../../cpp/lib/datalink/include/datalink/services/ground_sender.hpp));
- on the `backend`, the watch of the records of a message type sent that
  way.

Each is a member of its owner, made at start-up once the manager is
started, and linked in a list of the manager, as the countdowns of
[time](time.md): nothing is allocated.

Why each hop is reliable on its own, with a ground delivery on top for
what must reach the `backend`:
[ADR-0005](../../decisions/0005-the-protocol-of-datalink.md). The
messages are Protocol Buffers made by nanopb
([ADR-0001](../../decisions/0001-protobuf-nanopb.md)).

A message type belongs to the component that defines it, in a `.proto` of
its own, with its id ([The envelope and the ids](#the-envelope-and-the-ids)).
Its delivery, `ACKED` or `NO_ACK`, is set by a `MessageDelivery` next to
it
([message_delivery.hpp](../../../cpp/lib/datalink/include/datalink/services/message_delivery.hpp)):
a type with none is `ACKED`, and a type sent through the ground delivery
needs none. `datalink` knows none of the messages it carries: `send()`
and the watches are templates, which encode and decode the message in the
code of its component.

## Nodes

To `datalink`, a **node** is a running program that holds an end of it:
a `flight-controller`, a `gateway`, the `backend`. It is not the node of
[containers](../containers.md#terms), what a program runs on. Each node
has:

- a **type**, the name of its program, the same for the two variants of
  the `flight-controller`;
- an **identity**, a `uint64_t` ([concepts](../concepts.md#identity));
- a **start number**, a `uint32_t` drawn at random at each start of the
  program, which tells a restart apart.

The program gives them to `DatalinkManager`, which does not know where
they come from. On the laptop, `drawRandomNumber()` draws the identity and
the start number
([random_number.hpp](../../../cpp/lib/datalink/include/datalink/linux/random_number.hpp)).
TBD: where a board reads its identity and draws its start number; blocked
by the programs of the boards starting `datalink`.

A **neighbour** is the peer at the other end of a link, told apart by the
link: an address and a port over UDP, nothing on a UART. A node knows its
neighbours through the link layer, and the other nodes, near or behind a
relay, through the node layer.

## Variants

What differs between the nodes is the driver of `datalink`, its thread and
its lock, behind `AbsDatalinkDriver`, and its links to the neighbours,
behind `AbsLink`. Each is in the target of its node, which the program
links; the layers, in `quadrille-datalink`, are the same on every node.

| Piece                    | Target                         | What it is                                                                                                                                                                                 |
| ------------------------ | ------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `ThreadDatalinkDriver`   | `quadrille-datalink-linux`     | A thread of the OS, woken by a condition variable; a `std::mutex`.                                                                                                                         |
| `UdpLink`                | `quadrille-datalink-linux`     | UDP on the laptop, received in a thread of its own.                                                                                                                                        |
| `FreeRtosDatalinkDriver` | `quadrille-datalink-stm32f405` | A FreeRTOS task, woken by a task notification; a static FreeRTOS mutex.                                                                                                                    |
| `EspDatalinkDriver`      | `quadrille-datalink-esp32c3`   | A task of the FreeRTOS of ESP-IDF, woken by a task notification; a static mutex.                                                                                                           |
| `MemoryLink`             | None: a header of `tests/`     | Ends in memory, joined two by two or one to several; an end may frame its blocks as a byte stream does, and flip a bit of one frame in n. For the unit tests and the checks on the boards. |

TBD: the UART link of each board, and the UDP link of the Wi-Fi module;
blocked by the programs of the boards starting `datalink`. The framing of
a byte stream is already there for the UART
([The transports](#the-transports)).

Each node has its own code, as in [time](time.md#variants), by the
owner's choice: the drivers of the two boards share nothing, with each
other nor with the drivers of `time`. On a board, the task of `datalink`
has the priority below the tasks of the clocks, so that its work never
delays a clock, and a stack sized so that a quarter of it stays free. The
check of the Wi-Fi module measures it; on the flight controller board, the
stacks are estimated, and not measured yet ([Risks](#risks)).

Each driver of a board is checked on its board, by the scenario of
[board_scenario.hpp](../../../cpp/lib/datalink/tests/board_scenario.hpp),
which also runs on the laptop as a unit test: three nodes, a drone, a
`gateway` and a ground, over two pairs of `MemoryLink` framed as on a
UART, one frame in ten damaged on every end. The drone sends acknowledged
messages, then records of the ground delivery, half of them while the hop
to the ground is down for 2 s; every one arrives once. Each line of log of
the three nodes goes to the ground too, through a `GroundSender` of the
drone, as the sink of [diag](diag.md#the-log-of-the-ground) does: the
stacks measured hold the deepest chain of the task of `datalink`, a log of
its own encoded into a record.
[Build](../../process/build.md#commands) says how each check runs.

## Inside

### The layers

From the transport up. Each layer is passive: it is given the time, arms
no timer, starts no thread, and tells the next one by a call. None is
reentrant: a link gives its blocks to a queue, which the thread of
`datalink` empties between the calls of the layers.

| Layer           | Code                                                                                                                                                                                                     | Does                                                                                                                       |
| --------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------- |
| Link            | [abs_link.hpp](../../../cpp/lib/datalink/include/datalink/services/abs_link.hpp)                                                                                                                         | One transport. Gives whole, intact blocks, each from a neighbour, and sends a block to a neighbour.                        |
| Framing         | [stream_frame.hpp](../../../cpp/lib/datalink/include/datalink/utilities/stream_frame.hpp), [framing_decoder.hpp](../../../cpp/lib/datalink/include/datalink/services/framing_decoder.hpp)                | On a byte stream only, inside its link: delimits a block and checks it.                                                    |
| Link layer      | [link_layer.hpp](../../../cpp/lib/datalink/include/datalink/services/link_layer.hpp)                                                                                                                     | Per neighbour of one link: handshake, heartbeat, version, acknowledgement and retry of a frame, duplicates.                |
| Node layer      | [node_layer.hpp](../../../cpp/lib/datalink/include/datalink/services/node_layer.hpp), [node_table.hpp](../../../cpp/lib/datalink/include/datalink/services/node_table.hpp)                               | The table of the nodes, the announcements, the routes, the relay, a message to its listener.                               |
| Ground delivery | [ground_stream.hpp](../../../cpp/lib/datalink/include/datalink/services/ground_stream.hpp), [ground_receive_streams.hpp](../../../cpp/lib/datalink/include/datalink/services/ground_receive_streams.hpp) | Numbers, keeps and sends again what goes to the `backend`, until it acknowledges it; delivers each record once, any order. |

`DatalinkManager` holds the layers of its node, one link layer per link,
the thread that runs them, and the watches and the senders of the
components.

### The link layer

Its header says how it behaves. What it does not say is why:

- A neighbour is **up** once a `HELLO` or a `HELLO_ACK` of the same
  version comes from it, and **down** until then. While the fixed
  neighbour of the link, if it has one, is down, a `HELLO` goes to it
  every `helloPeriod`: a link up again is seen at once. The side with no
  fixed neighbour, as the `backend`, only answers.
- A frame other than a greeting from a neighbour not up is answered by a
  `NACK`, and a `NACK` puts the neighbour down. So an announcement waits
  for the handshake, and a `backend` that restarted, with no fixed
  neighbour, makes the drone greet it again. A `NACK` always names the id
  0, "not connected": putting the neighbour down fails every frame in
  flight to it, so naming one would change nothing, and the ids of a
  `DATA` use 0 too.
- The `NACK` that puts the fixed neighbour down greets it at once; the
  `NACK` of the other frames of the same window find it down, and the
  `HELLO` keep their period: each `HELLO` makes the other side fail its
  frames in flight.
- A neighbour of another version is **incompatible**: only greetings are
  exchanged with it, with no `NACK`, and the node logs it once. Its place,
  as the place of a neighbour down, may go to a new neighbour.
- The ids received from a neighbour, to tell a duplicate, are forgotten
  each time it goes up or down, and after `neighbourLostAfter` with no
  `DATA`. On every way up, not only on a `HELLO`: a `backend` that
  restarted is greeted by the drone, and sends no `HELLO` itself; its new
  ids must not be taken for duplicates.
- A `DATA` is sent again every `ackTimeout`, `retries` times at most, then
  it fails: it is dropped and counted. It is never sent again once its
  receiver may have forgotten its id, so it is never delivered twice; the
  timing of each link checks it at compile time
  ([link_timing.hpp](../../../cpp/lib/datalink/include/datalink/models/link_timing.hpp)).
- The window towards a neighbour holds `MAX_IN_FLIGHT_PER_NEIGHBOUR`
  frames, and takes a new one only while its id is less than 64 ids past
  the oldest in flight to that neighbour. The receiver tells a duplicate
  by a bitmap of the 64 ids below the highest it has: a frame stuck while
  the others are acknowledged would otherwise let the ids in flight spread
  past it, and a retry be taken for new.
- The receiver acknowledges each `DATA` at once, duplicate or not, and
  gives it up only when it is new. Order is not kept: a `DATA` sent again
  arrives after those sent behind it.
- A block the transport refuses to send is as one it loses: the
  acknowledgement covers it.

### The node layer

Each node **announces** itself, its type, its start number and its
display offset or that it does not know it, every `ANNOUNCE_PERIOD` to
each neighbour up of each link, and at once to a neighbour that comes up,
as `DATA_NO_ACK`.

Each node keeps a **table of the nodes** it has heard: for each, its
type, its start number, its display offset, and its **route**, the link
and the neighbour on it through which any frame of it last came. A node
is:

- **appeared** when its announcement comes, and it is not in the table or
  was lost. Only an announcement makes a node appear, as it brings the
  type and the display offset;
- **lost** when nothing has come from it for `LOST_AFTER`, or at once when
  the neighbour of its route goes down;
- **restarted** when it announces another start number: it is lost,
  unless it already was, then appeared, and logged as restarted;
- **forgotten** when its place is needed: a node that appears while the
  table is full takes the place of the lost node heard the longest ago.
  With no lost node, the node that appears is ignored: counted at each of
  its announcements, and logged once until a place is freed.

A lost node stays in the table: heard again with the same start, it
goes on where it was. A component learns that a node of a type appeared
or was lost through the watch of that type.

A message to a node goes to the neighbour of its route; a message to a
type, to the neighbour of the route of each node of that type heard, each
neighbour once. A message to a type with no node heard, or to a node lost,
is dropped and counted: a program sends to a node once its watch of the
nodes tells it appeared. A block the link layer refuses, its neighbour not
up or its window full, is dropped and counted (`linkRefused`), and `send()`
has already answered `OK`, as it only queues the message. So an `ACKED`
message whose first hop has its window full is lost at its own node: the
ground delivery fills that window while it drains a backlog, which is
normal traffic for it. A message from a node not heard, or lost, is
dropped and counted, though its hop acknowledged it: the receiver must
have heard the sender before its messages count. Over UDP, the `backend`
can only reach the addresses it has heard: a simulated
`flight-controller` knows the port of the `backend`, and is heard first.

The **relay**: a node gives a message that is not for it to the route of
its destination, with the delivery it came with, and an announcement to
each neighbour up of its other links. Nothing goes back on the link it
came from: a node with one link relays nothing, so the `backend` relays
nothing between drones, and only the `gateway` relays. A relay whose next
hop is down, or whose window towards it is full, drops the message and
counts it: an `ACKED` message through the `gateway` is reliable on each
hop, not from end to end. The relay assumes a tree: it keeps no count of
hops and drops no message seen before.

### The ground delivery

What a drone sends to the `backend` and must reach it after a loss of the
link, the log lines, then the telemetry, goes through the **ground
delivery**, a layer above the node layer
([QG-3](../../specs/context.md#quality-goals)). Each hop retries on its
own, but the `gateway` acknowledges what it cannot send on while the
Wi-Fi is down: the ground delivery keeps each message on the drone until
the `backend` has it. It serves one destination, the `backend`, of which
the system has one.

The sender, `GroundSender` over a `GroundStream`, one per message type and
node:

- It numbers the **records** of its type from 1, and keeps each in a slot
  its owner gives until the `backend` acknowledges it. A record carries
  the start number of its sender, its number, the oldest number the sender
  still holds, the id of its type and its message.
- A send fails when no slot is free, counted, and the caller decides.
- It sends while a `backend` is heard, in the thread of `datalink`, into
  the room of the window of the first hop towards it, which it asks before
  each record: a backlog drains at the pace of the first hop, and a full
  window is normal traffic for it, not a fault. While no `backend` is
  heard, it sends nothing and keeps everything.
- A record is due when it was never sent, when it was sent `GROUND_RETRY`
  ago and is not acknowledged, and every record held when a `backend`
  appears. The due records go oldest first, the retries with the others,
  so that the window of the `backend` moves on. None goes `GROUND_WINDOW`
  or more past the oldest held: the `backend` would drop it.
- The records go as `ACKED` messages: each hop already retries, so
  `GROUND_RETRY` only covers what a hop dropped, as the `gateway` while
  the Wi-Fi is down.

The receiver, `GroundReceiveStreams`, on the `backend`:

- It keeps a stream per start of a sender and message type: the number
  below which it has taken everything, and a bitmap of the `GROUND_WINDOW`
  records above it. A record further ahead is dropped and counted, and
  comes again.
- It delivers each record when it comes, in any order: the hops do not
  keep the order, and a record after a gap waits for nothing, so a retry
  on a hop never stalls the stream.
- It acknowledges the number and the bitmap, once per `GROUND_ACK_PERIOD`
  at most when something new was taken, and again for a duplicate. The
  sender frees every record either covers.
- A record is taken once the method of its watch answers that it took
  it. One the method refuses, or of a type no watch takes yet, is not
  acknowledged, and comes again. One whose message does not decode is
  counted and taken all the same: sent again, it would never decode.
- A new stream starts right below the oldest number its sender holds, and
  a stream moves up to it, never back: the sender frees only what a
  `backend` took, so every record held is delivered and none is taken for
  a duplicate. A record of another start of its sender replaces the
  stream of its type.
- A stream is forgotten when its sender is forgotten from the table, not
  when it is lost: heard again with the same start, it goes on, and none
  of its records whose acknowledgement was lost is delivered twice.

So a sender that restarts starts over at the `backend`, by its new start
number, and a `backend` that restarts, or a new one, gets every record not
acknowledged. The ground delivery covers only what goes to the `backend`:
a component that needs a node to answer, a command to a drone for
instance, adds its own answer and timeout.

### The counters

`counters()` gives, from any thread, what each layer dropped or refused
since the manager was made
([datalink_counters.hpp](../../../cpp/lib/datalink/include/datalink/models/datalink_counters.hpp)):
per link, the transport, the queue of the thread and the link layer; then
the node layer and the ground delivery. Each counter says in its header
what it counts. Two count wider than their name:

- `failedAfterRetries` counts every `DATA` dropped with no `ACK`: after
  its retries, and when its neighbour goes down, restarts or sends a
  `NACK`. `refusedNack` counts those a `NACK` failed, which are in both:
  the counters are not added up.
- `refusedFull` counts the sends a full buffer refused, not the messages
  lost: the sink of [diag](diag.md#the-log-of-the-ground) tries its report
  of the lines lost, then the line, so one line lost can count twice.

Nothing is logged per frame or per message: anything on the laptop can
send to the port of the `backend`, and a log per frame would flood the
log and, from a drone, the ground. `datalink` logs a node appeared, lost
or restarted, a neighbour of another version, the table full, a second
watch or sender of a type, and what fails at start-up. TBD: whether the
counts are logged at a period, or sent to the ground with the telemetry;
decided with the telemetry.

### The thread and the lock

`DatalinkManager` does all its work in the thread of its driver.
`send()`, `GroundSender::send()` and a block from a link only queue what
they bring and wake the thread: they return at once, whatever the links.
A `Timer` of the system clock wakes it every `TICK_PERIOD` too. Each turn
gives the blocks received to their link layer, the messages sent to the
node layer, the records due to the `backend`, then runs every layer: the
header of the manager says the order. The thread wakes at each tick, not
at the next time the layers return: a deadline waits at most one tick.

The lock of the driver guards what the thread shares with the other
threads. The thread holds it while it runs the layers, and releases it
around each call out of `datalink`: a block given to a link, a log, a
watch. So a watch may use the manager, and a log of `datalink` in its own
thread goes through the sink of `diag` that sends to the ground, back into
a `GroundSender` of the same manager, with no deadlock.

The thread calls the watches and the senders with no lock held, so it
cannot wait for one that is being destroyed: `stop()` comes before their
owners are destroyed, and is never called from the thread, so never from
a watch. The layers start in the first turn of the thread, once `init()`
has started the driver, the links and the tick.

### The memory

The program gives the manager its memory, a `DatalinkBuffers` of the
capacities it chooses
([datalink_buffers.hpp](../../../cpp/lib/datalink/include/datalink/models/datalink_buffers.hpp)),
and each `GroundSender` its slots; nothing is allocated
([CPP-7](../../../rules/coding-rules/cpp.md#cpp-7-no-dynamic-allocation-on-a-board-once-started)).
The program of each node holds its own capacities. The table of the
`backend` holds 100 nodes at least, 50 `flight-controller` and 50
`gateway` ([QG-4](../../specs/context.md#quality-goals)); the table of a
drone, its `backend`, its `gateway`, and room to spare. The `backend`
holds a stream per sender and message type of the ground delivery, freed
only when its sender is forgotten from the table: its `GROUND_RECEIVERS`
are the nodes of its table times the message types sent that way. A node
that relays, and the `backend`, receive the window of each neighbour at
once: their queue of the blocks received is larger than the default.

On the flight controller board, a node of one link, with its window full
and its queues, takes about 14 KB, and a record held 216 bytes.

### The values

The periods, the sizes and the ids reserved to `datalink` are in
[datalink_constants.hpp](../../../cpp/lib/datalink/include/datalink/constants/datalink_constants.hpp),
and the times of the link layer of each transport, which its program
gives to each link, in
[link_timings.hpp](../../../cpp/lib/datalink/include/datalink/constants/link_timings.hpp).
Every time is on the system clock ([concepts](../concepts.md#time)): an
accelerated or paused simulation does not touch them.

| Value                         | Why                                                                                                                                                           |
| ----------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `ackTimeout`                  | Longer than a round trip on the transport.                                                                                                                    |
| `retries`                     | A few, as the layers the design follows ([ADR-0005](../../decisions/0005-the-protocol-of-datalink.md)); a frame lives `ackTimeout` x (`retries` + 1) at most. |
| `keepaliveAfter`              | Several heartbeats before `neighbourLostAfter`.                                                                                                               |
| `neighbourLostAfter`          | Longer than the life of a frame, so its duplicates are forgotten only once it cannot come again.                                                              |
| `helloPeriod`                 | A link up again is seen at once.                                                                                                                              |
| `ANNOUNCE_PERIOD`             | A drone seen on the ground less than 2 s after its power-up ([QG-3](../../specs/context.md#quality-goals)), with room for the Wi-Fi to join.                  |
| `LOST_AFTER`                  | Several periods of announcement: one announcement lost does not lose a node.                                                                                  |
| `GROUND_RETRY`                | Longer than a frame lives on every hop: it only covers what a hop dropped.                                                                                    |
| `GROUND_ACK_PERIOD`           | Few acknowledgements, even with many records.                                                                                                                 |
| `GROUND_WINDOW`               | Above what the hops hold in flight, so a record is dropped only past a real loss; within the 64 bits of the bitmap of an acknowledgement.                     |
| `TICK_PERIOD`                 | A deadline of a layer waits at most one tick, small beside the times of the links.                                                                            |
| `MAX_IN_FLIGHT_PER_NEIGHBOUR` | Below the 64 ids a receiver tells apart.                                                                                                                      |
| `PAYLOAD_SIZE`                | A message, in an envelope, in a block, in the buffers of every node.                                                                                          |
| `GROUND_PAYLOAD_SIZE`         | A message, in a record, in the payload of an envelope.                                                                                                        |

## Links

The contract of the links between the containers that carry the drone
data ([containers](../containers.md#links)), decided by their components:
`datalink` at both ends. Agreed, both ends being in this repository.

| Link                                    | Transport                        | Neighbour                                                                                                              |
| --------------------------------------- | -------------------------------- | ---------------------------------------------------------------------------------------------------------------------- |
| `flight-controller` `sim` - `backend`   | UDP on the laptop, by `UdpLink`. | The IPv4 address and the port of the sender. The `backend` binds a port that each simulated `flight-controller` knows. |
| `flight-controller` `board` - `gateway` | UART, framed.                    | None: one at each end. TBD: the UART link; blocked by the programs of the boards.                                      |
| `gateway` - `backend`                   | UDP on the Wi-Fi network.        | TBD, with how the `gateway` finds the `backend`; blocked by the programs of the boards.                                |

### The transports

A transport gives only whole, intact blocks, each with its neighbour
([abs_link.hpp](../../../cpp/lib/datalink/include/datalink/services/abs_link.hpp)).
How it checks them is its own, and what it drops it counts:

- **On a byte stream**, a UART: a block is sent as
  `COBS(block || CRC16) || 0x00`, the CRC over the block, big-endian,
  before COBS
  ([stream_frame.hpp](../../../cpp/lib/datalink/include/datalink/utilities/stream_frame.hpp),
  [crc16.hpp](../../../cpp/lib/datalink/include/datalink/utilities/crc16.hpp)).
  The decoder takes the bytes in any chunks; any `0x00` ends a frame, so
  a frame cut or garbage is dropped at the next delimiter. A frame that
  fails COBS or the CRC, or is longer than a block, is dropped and
  counted, with no answer: the link layer sends it again.
- **Over UDP**: one datagram is one block, checked by the checksum of UDP:
  no CRC is added. A datagram longer than a block is dropped, counted, and
  logged once per second at most, whatever arrives between.

### The blocks of the link layer

A block starts with its kind, a byte
([link_kind.hpp](../../../cpp/lib/datalink/include/datalink/types/link_kind.hpp)).
The start number is big-endian.

| Kind          | Bytes after the kind                              | Answer                                                                                          |
| ------------- | ------------------------------------------------- | ----------------------------------------------------------------------------------------------- |
| `HELLO`       | The version of the protocol, the start number (4) | `HELLO_ACK`, whatever the version.                                                              |
| `HELLO_ACK`   | The version of the protocol, the start number (4) | None.                                                                                           |
| `DATA`        | The id, then the envelope                         | `ACK` with the same id, duplicate or not; `NACK` from a receiver to which the sender is not up. |
| `DATA_NO_ACK` | The envelope                                      | None; `NACK` from a receiver to which the sender is not up.                                     |
| `ACK`         | The id acknowledged                               | None.                                                                                           |
| `NACK`        | 0: the receiver is not connected                  | None. Puts a neighbour up down, failing every `DATA` in flight to it, and greets it if fixed.   |
| `KEEPALIVE`   | None                                              | None; `NACK` from a receiver to which the sender is not up.                                     |

The version is the byte after the kind of a greeting in every version of
the protocol, so that a node of another version is told apart, and
refused. The current one is `PROTOCOL_VERSION`. A block of an unknown
kind or of a wrong size is dropped and counted.

### The envelope and the ids

The envelope of a message, in a `DATA` or a `DATA_NO_ACK`, holds its
source, its destination, one node by its identity or every node of a
type, the id of its message type, and the message
([datalink.proto](../../../cpp/lib/datalink/proto/datalink.proto), with
its sizes in
[datalink.options](../../../cpp/lib/datalink/proto/datalink.options)),
encoded by nanopb. An envelope that does not decode is dropped and
counted. The messages of `datalink` itself, the announcement, the record
of the ground delivery and its acknowledgement, are in the same `.proto`.

Every id of a message type is in the registry of the ids,
[message-ids.txt](../../../cpp/config/message-ids.txt), with the component
that owns it, and set in the `.options` of its message by the `msgid`
option of nanopb; [build](../../process/build.md#message-ids) says how
the registry is checked. The ids 1 to 15 are reserved to `datalink`, and
`send()` and the watches take only the ids above.

## Rules not followed

- [CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected):
  `send()` and `GroundSender::send()` log none of their failures, as a log
  would come back into them through the sink of `diag` that sends to the
  ground. They return them, and their caller logs them when it can. What
  the layers drop is counted, not logged
  ([The counters](#the-counters)).
- [ADR-0002](../../decisions/0002-freertos-on-the-flight-controller.md):
  `datalink` is called from any thread, as a low layer, yet has a thread
  of its own per node, as `time` has. Its periodic work, the greetings,
  the retries, the announcements, the losses and the ground delivery, has
  no caller to run in, and `send()` returns without waiting for a link.

## Risks

- Two `backend` on the same network would share the records, each
  acknowledging part of them. The system has one ground
  ([context](../../specs/context.md#actors)).
- An `ACKED` message that is not sent through the ground delivery is
  reliable on each hop only. A relay whose next hop is down, or whose
  window towards it is full, drops it: an `ACKED` message relayed while
  the next hop is down is lost. The scenario of the checks of the boards
  therefore sends its acknowledged messages before the hop goes down, and
  before the records fill the window of the relay.
  The ground delivery sends its records again, at the cost of a
  `GROUND_RETRY` each: in the unit tests, the drain after a hop down 3 s
  takes 1.35 s, or 11 s when the `gateway` runs its turn after the
  `backend`, its window full of blocks it then drops. TBD: whether the
  relay holds a block until its next hop has room, or takes the
  acknowledgements before the frames in a turn; blocked by the owner's
  choice, and by the timing of the real `gateway`.
- An `ACKED` message sent while the window of its first hop is full, as
  while the ground delivery drains a backlog, is dropped at its own node,
  counted in `linkRefused` and `refusedWindowFull`, though `send()`
  answered `OK`. TBD: whether `send()` holds such a message, or refuses it,
  as a back-pressure at the origin; blocked by the owner's choice, with the
  relay above.
- The relay assumes a tree, only the `gateway` relaying: a cycle of relays
  would carry a message round and round. TBD: a count of hops, or the
  messages seen dropped; blocked by the owner's choice.
- A neighbour that restarts quicker than `neighbourLostAfter` is seen by
  its `HELLO`, or, with no fixed neighbour, by the `NACK` its first frame
  gets: a `HELLO_ACK` lost makes it send `HELLO` again, which fails the
  frames in flight on the other side.
- The first messages of a node to a node that has not heard it yet are
  dropped; a record relayed just as a link comes back may reach the
  `backend` before it hears the drone again, and comes again after
  `GROUND_RETRY`.
- The records reach the `backend` out of order: the log file holds them
  in the order they arrived, and the display time of each line sorts them.
- A record taken by a `backend` that stops before its acknowledgement
  goes is delivered again to the next one. A late record of an old start
  of a sender replaces the stream of the new start, whose records still
  held are then delivered again. TBD: whether a stream ignores a start
  older than its own; blocked by the owner's choice.
- An id of the registry used by two `.proto` is caught by its check only
  if the check runs. The check reads a `msgid` alone on its line of a
  `.options`: one written with other options on the same line is not
  seen.
- A random identity could collide with another; at 64 bits and 100 nodes,
  the odds are negligible.
- A watch or a sender is called in the thread of `datalink`, with no lock
  held: destroyed while the manager runs, it is used once gone. On a
  board, the owners live as long as the program.
- On the flight controller board, an assertion of `datalink` that fails,
  or an index out of range, stops the board in an endless loop, its
  interrupts on, with no watchdog
  ([startup.cpp](../../../cpp/node/stm32f405/startup.cpp)). TBD: what the
  board does on such a fault in flight; blocked by the owner's choice.
- On the flight controller board, the stacks are estimated, not
  measured: the check of the board has not run yet. The stack of the task
  of `datalink` is sized from what the Wi-Fi module measures with the same
  scenario, and from the frames the compiler gives (`-fstack-usage`): its
  deepest chain, with a sink of the logs that sends to the ground, takes
  about 2.2 KB of its 4 KB. TBD: the measure of the check of the board;
  blocked by its run on the board.
- `MemoryLink` is a test double, and not thread-safe: its ends are joined,
  framed and started before the threads of `datalink` run, and only
  `setDown()` and `dropNext()` are called while they run.

## Debt

- The thread and the lock are written for each node, in `datalink` as in
  `time`, rather than on the active object that
  [technology](../technology.md#choices) leaves TBD. They move to it once
  it is made, which is the owner's choice.
- Some drops are not counted: a message of an id no watch takes, or
  reserved to `datalink` and unused; a record that reaches a node that is
  not a `backend`; an acknowledgement of the ground delivery from a node
  that is not one; a message refused by a second sender of a type. They
  get a counter when the counts are read on the ground.
- The ignored node of a full table is counted at each of its
  announcements, about four a second, relayed ones included, though its
  log is written once. TBD: whether the count, too, is once per node;
  blocked by the owner's choice.
