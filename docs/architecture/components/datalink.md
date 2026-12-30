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
  - [The services](#the-services)
  - [The reliable delivery](#the-reliable-delivery)
  - [The bulk lane](#the-bulk-lane)
  - [The counters](#the-counters)
  - [The thread and the lock](#the-thread-and-the-lock)
  - [The memory](#the-memory)
  - [The values](#the-values)
- [Links](#links)
  - [The transports](#the-transports)
  - [The frames of the link layer](#the-frames-of-the-link-layer)
  - [The blocks of the bulk lane](#the-blocks-of-the-bulk-lane)
  - [The envelope and the ids](#the-envelope-and-the-ids)
- [Limitations](#limitations)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)
- [Debt](#debt)

## Code

[`cpp/lib/datalink`](../../../cpp/lib/datalink): the messages between the
nodes of the system. A component uses it through `DatalinkManager`
([datalink_manager.hpp](../../../cpp/lib/datalink/include/datalink/services/datalink_manager.hpp)):

- `send()`, to one node or to every node of a type;
- the watch of a message type, and the watch of the nodes of a type;
- the [reliable delivery](#the-reliable-delivery): a sender of a message
  type, which keeps each message until its destination has it, the
  destination given at each send
  ([reliable_sender.hpp](../../../cpp/lib/datalink/include/datalink/services/reliable_sender.hpp))
  or chosen from a node type
  ([one_of_type_sender.hpp](../../../cpp/lib/datalink/include/datalink/services/one_of_type_sender.hpp),
  [each_of_type_sender.hpp](../../../cpp/lib/datalink/include/datalink/services/each_of_type_sender.hpp)),
  which also tells, with `held()`, the records it still holds;
  and the receiver of a message type, made by `receiveReliable()`
  ([reliable_receiver.hpp](../../../cpp/lib/datalink/include/datalink/services/reliable_receiver.hpp)).

Each is a member of its owner, made at start-up once the manager is
started, and linked in a list of the manager, as the timers of
[act_timer](../../../libs/ACT-Cpp-Packages/lib/act_timer/README.md):
nothing is allocated.

Why each hop is reliable on its own, with a reliable delivery on top for
what must reach its destination:
[ADR-0005](../../decisions/0005-the-protocol-of-datalink.md). The
messages are Protocol Buffers made by nanopb
([ADR-0001](../../decisions/0001-protobuf-nanopb.md)).

A message type belongs to the component that defines it, in a `.proto` of
its own, with its id ([The envelope and the ids](#the-envelope-and-the-ids)).
Its delivery, `ACKED` or `NO_ACK`, is set by a `MessageDelivery` next to
it
([message_delivery.hpp](../../../cpp/lib/datalink/include/datalink/services/message_delivery.hpp)):
a type with none is `ACKED`, and a type sent through the reliable delivery
needs none. `datalink` knows none of the messages it carries: `send()`,
the watches, the senders and `receiveReliable()` are templates, which
encode and decode the message in the code of its component.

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
On a board, `readHardwareIdentity()` of the target of its node reads the
identity from the hardware, so that it is the same at each power-up, and
draws the start number:

| Node                    | Identity                                                                                                                                                                                           | Start number                                                                 |
| ----------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------- |
| Flight controller board | The unique ID of the STM32, 96 bits, hashed to 64 bits by `identityFromUniqueId()` ([hardware_identity.hpp](../../../cpp/lib/datalink/include/datalink/utilities/hardware_identity.hpp)).          | A word of the RNG of the STM32.                                              |
| Wi-Fi module            | The base MAC address of the ESP32-C3, from its eFuses, 48 bits in 64 by `identityFromMac()` ([hardware_identity.hpp](../../../cpp/lib/datalink/include/datalink/utilities/hardware_identity.hpp)). | `esp_random()`, read once the Wi-Fi is started: its entropy needs the radio. |

The hash and the packing are portable code
([hardware_identity.hpp](../../../cpp/lib/datalink/include/datalink/utilities/hardware_identity.hpp)),
unit tested on the laptop. Two boards whose unique IDs hash to the same 64
bits share an identity; at a few boards, the odds are negligible.

A **neighbour** is the peer at the other end of a link, told apart by the
link: an address and a port over UDP, nothing on a UART. A node knows its
neighbours through the link layer, and the other nodes, near or behind a
relay, through the node layer.

## Variants

What differs between the nodes is the links to the neighbours, behind
`AbsLink`. Each is in the target of its node, which the program links; the
layers, in `quadrille-datalink`, are the same on every node. So is the
thread: an active object of `act_ao`, which the program makes, gives the
manager and starts, with the name, the priority and the stack of its node
([The thread and the lock](#the-thread-and-the-lock)).

| Piece         | Target                         | What it is                                                                                                                                                                                                                         |
| ------------- | ------------------------------ | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `UdpLink`     | `quadrille-datalink-linux`     | UDP on the laptop: a socket of the discovery, on a shared port, one of the data, on a port the system picks; a sender of the laptop named `127.0.0.1`. Received in a thread of its own.                                            |
| `Usart1Link`  | `quadrille-datalink-stm32f405` | USART1 of the flight controller board, over a `UsartPort` of [uart](uart.md), through the DMA both ways; received in the thread of `datalink`, which its interrupt wakes.                                                          |
| `EspUartLink` | `quadrille-datalink-esp32c3`   | UART_NUM_1 of the Wi-Fi module, its bytes moved by the DMA (UHCI) both ways; received in a FreeRTOS task of its own, which reads the ring of the DMA.                                                                              |
| `EspUdpLink`  | `quadrille-datalink-esp32c3`   | UDP on the Wi-Fi module, over the sockets of lwIP, as `UdpLink`: the two sockets, both with `SO_BROADCAST` (the laptop sets it on its data socket only); a broadcast to `255.255.255.255`. Received in a FreeRTOS task of its own. |
| `MemoryLink`  | None: a header of `tests/`     | Ends in memory, joined two by two or one to several; an end may encode its frames as a byte stream does, and flip a bit of one in n.       For the unit tests and the checks on the boards.                                        |

Each link has its own code for its node, as in [time](time.md#variants),
by the owner's choice. A link receives in one of two ways, which `AbsLink`
([abs_link.hpp](../../../cpp/lib/datalink/include/datalink/services/abs_link.hpp))
names:

- In a receive task or thread of its own: `UdpLink`, `EspUartLink`,
  `EspUdpLink`. On the Wi-Fi module, the receive task has the priority
  below the thread of the timers, and the object of `datalink` the
  priority below it: the receive task empties the ring of the DMA of
  the UART, or the mailbox of a socket that lwIP fills, and is never
  preempted by the work of `datalink`, which never delays a timer; it
  waits at most a turn of `datalink` for its lock, under priority
  inheritance.
- In the thread of `datalink`: `Usart1Link`, which has no task. The
  interrupt of its port only tells the manager that bytes came,
  `onReceiveDue()` of the listener, which wakes the thread; each turn
  first has every link give what it received, `receivePending()`, the lock
  released ([The thread and the lock](#the-thread-and-the-lock)). So the
  thread of `datalink` reads the receive ring of USART1 at each half of it
  at the latest, or the DMA writes over it ([Risks](#risks)).

`Usart1Link`
([usart1_link.hpp](../../../cpp/lib/datalink/include/datalink/stm32f405/usart1_link.hpp))
keeps what is of `datalink`: the framing, the decoder, the
listener, its counts, and the lock that lets `stop()` wait for a read of
the ring in progress. Its USART is a port of [uart](uart.md), which the
program makes with the rings that `Usart1Link` sizes.

The object of `datalink` has a stack sized so that a quarter of it stays
free:

| Node                    | Thread of the timers                                       | Object of `datalink`                               |
| ----------------------- | ---------------------------------------------------------- | -------------------------------------------------- |
| Flight controller board | `Tim5TimerManager`, `configMAX_PRIORITIES - 1`, 1024 bytes | `configMAX_PRIORITIES - 4`, 4096 bytes, 1024 words |
| Wi-Fi module            | `TimerManager`, `configMAX_PRIORITIES - 3`, 3072 bytes     | `configMAX_PRIORITIES - 5`, 3584 bytes             |
| Laptop                  | `TimerManager`, named `timers`                             | Named `datalink`                                   |

The check of each board measures the stack the object leaves free, with a
`StackProbe`, a service of the tests that reads it at each turn
([stack_probe.hpp](../../../cpp/lib/datalink/tests/stack_probe.hpp)). The
figures below were measured on the active objects, on the bench of commit
`03ec876`: the scenario on the board, and on the module the check of the
path `UART`, which runs it on the in-memory link:

| Board                   | Stack of `datalink` | Left free, at the least                 | A quarter |
| ----------------------- | ------------------- | --------------------------------------- | --------- |
| Flight controller board | 1024 words          | `gateway` 404, drone 448, ground 498    | 256       |
| Wi-Fi module            | 3584 bytes          | drone 1252, `gateway` 1196, ground 1252 | 896       |

The task that runs the scenario leaves 399 words on the board and 976 bytes
on the module. In the speed test of the UART link, the object of `datalink`
leaves 465 words on the board and 1288 bytes on the module, the receive
task of the link 408 words and 2988 bytes, and the task of the test 229
words and 1324 bytes. On the board, those figures are of `Usart1Link`
with a receive task of its own. On the bench of the merge of `main`, where
the object of `datalink` reads the UART too, it leaves 465 words of 1024 in
the speed test of the UART link, and, in the scenario, drone 446,
`gateway` 416, ground 499.

On the board, the scenario ended with `done` 1, 200 records received by
the ground, 50 acknowledged messages received, no duplicate, none refused
for lack of room, 14 lines of log received, the backend lost once, 25
frames dropped by the relay, in 2280 ms; on the module, every record of
2000 reached the other end each way, none missing, none unacknowledged.

The check of each board also reads the least stack the thread of the timers
has left, from the call of a timer once the checks ran. On the bench of
commit `9c87894`: 162 words of its 256 on the board, 2560 bytes of its 3072
on the module, after the checks of the path `UART`.

`datalink` is checked on each board by the scenario of
[board_scenario.hpp](../../../cpp/lib/datalink/tests/board_scenario.hpp),
which also runs on the laptop as a unit test: three nodes, a drone, a
`gateway` and a ground, over two pairs of `MemoryLink` framed as on a
UART, one frame in ten damaged on every end. The drone sends acknowledged
messages, then records of the reliable delivery, through a
`OneOfTypeSender` to the ground, half of them while the hop to the ground
is down for 2 s; every one arrives once. Each line of log of the three
nodes goes to the ground too, through a second `OneOfTypeSender` of the
drone, as the sink of [diag](diag.md#the-log-of-the-ground) does: the
stacks measured hold the deepest chain of the thread of `datalink`, a log
of its own encoded into a record.
[Build](../../process/build.md#commands) says how each check runs.

The whole link is measured by the speed test of
[link_speed_test.hpp](../../../cpp/lib/datalink/tests/link_speed_test.hpp),
on one of three paths at a time, a node at each end, each in the test
program of its node:

| Path    | The two ends                           | The Wi-Fi module                                | Theoretical |
| ------- | -------------------------------------- | ----------------------------------------------- | ----------- |
| `UART`  | Flight controller board, Wi-Fi module. | An end, over `EspUartLink`.                     | The UART.   |
| `WIFI`  | Wi-Fi module, ground.                  | An end, over `EspUdpLink`.                      | None.       |
| `CHAIN` | Flight controller board, ground.       | The relay, over `EspUartLink` and `EspUdpLink`. | The UART.   |

The ground is `ground-speed-check`, a `backend` over `UdpLink` on the
laptop ([build](../../process/build.md#targets)). An end sends its records
of the reliable delivery to the other as fast as its sender takes them,
takes those of the other, and logs what it measured: the path, the
throughput, the records lost or taken twice, and the counters. A run
passes when every record arrives once, none lost and none taken twice; the
throughput is reported, not graded. It is read against the theoretical
one of the UART on the path, its narrowest hop; the Wi-Fi has no rate to
compare to, so `WIFI` has none. One way, it is expected close to it. Both
ways at once, each `ACK` waits behind the encoded frames of the other
way in the send ring, so the window of the link bounds each way: the share of each
is expected well below the one-way share, and that is the design, not a
fault. A refused send is tried again after the sleep the node gives: 1 ms,
on the boards too, whose tick is 1000 Hz.

On `CHAIN`, the Wi-Fi module is the relay of
[link_relay_node.hpp](../../../cpp/lib/datalink/tests/link_relay_node.hpp):
a node of two links that sends and takes nothing of its own. It waits for
the two ends, runs until it relayed nothing new for as long as an end
waits for a record, then logs its counters, `relayed` among them. It
grades nothing: the ends do. As every relay, it drops a message its next
hop cannot take ([Risks](#risks)): the records of the way into the
narrower hop come again by the reliable delivery after `RELIABLE_RETRY`,
so that way is the slower one. With the UART at 921600, it is the
narrower hop, so the way to the board is the slow one
([Limitations](#limitations)).

Each path also runs on the laptop as a unit test, over `MemoryLink`:
`UART` over a pair framed as on a UART, one frame in ten damaged on each
end; `WIFI` over a pair as over UDP, timed by `UDP_TIMING`; `CHAIN`
through a relay between the two.
[speed_test_settings.hpp](../../../cpp/lib/datalink/tests/speed_test_settings.hpp)
sets the path, the way, the baud rate, the window and the datagram size of
a run, read by every program of the path so that the ends never differ;
[tests](../../process/tests.md#manual-tests) says how it runs.

The speed test reports, per link of an end, the counters of its link layer
and the round trips it measured: `roundTrips`, their count, the mean, the
shortest and the longest, in microseconds. It also logs the window and the
datagram size of the run, `settings: window` and `settings: datagram size`,
so a report tells which run it is.

Two settings are the levers of the throughput of the UDP links:

- `SPEED_TEST_UDP_WINDOW`, the most `DATA` in flight to a neighbour on a UDP
  link, 16 by default, up to `MAX_WINDOW`. It applies to the `WIFI` path
  only, both ends taking it. The UART links keep 16, and so does `CHAIN` on
  both its hops.
- `SPEED_TEST_DATAGRAM_SIZE`, the most bytes of a datagram of a UDP link,
  `UDP_DATAGRAM_SIZE` by default. `ONE_FRAME_DATAGRAM_SIZE` sends one frame
  per datagram: the baseline of the bench.

The relay of `CHAIN` keeps a window of 16 on both its links, whatever
`SPEED_TEST_UDP_WINDOW`, for the RAM of the module, and the ground takes 16
on `CHAIN` too, so that both hops of the chain have the same window; its
UDP link takes the datagram size. So `CHAIN` does not tell the levers
apart: the runs that do are those of `WIFI`.

A run of `WIFI` is read against its round trip:

- The throughput grows with the window, and the shortest round trip stays
  where it was: the window caps. A bigger window is the lever.
- The throughput does not grow with the window, and the round trip grows
  with it: the frames queue, so the packets per second cap. Packing, 1400
  bytes against one frame, then raises the throughput.
- The mean round trip tells the queue: far above the shortest, the frames
  wait in the module, lwIP or the radio.
- Only a `DATA` acknowledged at its first send is measured, and a `DATA`
  is sent again at the first turn past its `ackTimeout` (100 ms on UDP): a
  round trip past `ackTimeout` is measured only when that turn comes late.
  So a window too large under the packets shows as: a `roundTrips` count
  well below the records acknowledged, `link layer: duplicates` on the
  receiver, possibly `failedAfterRetries`, and a throughput that falls with
  the window instead of staying flat. Those are the sends again, which take
  the bandwidth the new ones would use.

Packing does not raise the cap of the window, which counts frames, not
bytes: it helps under the packets, and with a bigger window.
[Limitations](#limitations) gives what the bench measured, and what caps
each path.

## Inside

### The layers

From the transport up. Each layer is passive: it is given the time, arms
no timer, starts no thread, and tells the next one by a call. None is
reentrant: a link gives its frames to a queue, which the thread of
`datalink` empties between the calls of the layers.

A **frame** is what the link layer gives to a link and gets from it,
`FRAME_SIZE` bytes at most; on a byte stream, it goes as its **encoded
frame** ([The transports](#the-transports)). A **block** is what the
[bulk lane](#the-bulk-lane) carries, `BULK_BLOCK_SIZE` bytes at most.
A Wi-Fi frame or an Ethernet frame, under UDP, is another thing, and
always named in full.

| Layer             | Code                                                                                                                                                                                                                         | Does                                                                                                                           |
| ----------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------ |
| Link              | [abs_link.hpp](../../../cpp/lib/datalink/include/datalink/services/abs_link.hpp)                                                                                                                                             | One transport. Gives whole, intact frames, each from a neighbour; sends a frame to a neighbour, or broadcasts it.              |
| Framing           | [stream_frame.hpp](../../../cpp/lib/datalink/include/datalink/utilities/stream_frame.hpp), [framing_decoder.hpp](../../../cpp/lib/datalink/include/datalink/services/framing_decoder.hpp)                                    | On a byte stream only, inside its link: delimits a frame and checks it.                                                        |
| Link layer        | [link_layer.hpp](../../../cpp/lib/datalink/include/datalink/services/link_layer.hpp)                                                                                                                                         | Per neighbour of one link: discovery, handshake, heartbeat, version, acknowledgement and retry of a frame, duplicates.         |
| Node layer        | [node_layer.hpp](../../../cpp/lib/datalink/include/datalink/services/node_layer.hpp), [node_table.hpp](../../../cpp/lib/datalink/include/datalink/services/node_table.hpp)                                                   | The table of the nodes, the announcements, the routes, the relay, a message to its listener.                                   |
| Services          | [abs_datalink_service.hpp](../../../cpp/lib/datalink/include/datalink/services/abs_datalink_service.hpp), [abs_datalink_service_port.hpp](../../../cpp/lib/datalink/include/datalink/services/abs_datalink_service_port.hpp) | What components hold to communicate, run in the thread of `datalink`: the reliable delivery, and the helpers to come.          |
| Reliable delivery | [reliable_stream.hpp](../../../cpp/lib/datalink/include/datalink/services/reliable_stream.hpp), [reliable_receive_streams.hpp](../../../cpp/lib/datalink/include/datalink/services/reliable_receive_streams.hpp)             | A service. Numbers, keeps and sends again what goes to a node, until it acknowledges it; delivers each record once, any order. |
| Bulk lane         | [bulk_lane.hpp](../../../cpp/lib/datalink/include/datalink/services/bulk_lane.hpp)                                                                                                                                           | A service, beside the link and node layers: blocks to the `backend`, from hop to hop, over the links.                          |

`DatalinkManager` holds the layers of its node, one link layer per link,
the thread that runs them, the watches of the components, and the list
of the [services](#the-services) the components link in it. It names no
node type, and none of the services: what a node does depends on what
its program and its components send, not on its role.

### The link layer

Its header says how it behaves. What it does not say is why:

- Each link layer **beacons**: it broadcasts a `BEACON`, its version and
  its start number, at `start()`, then every `beaconPeriod`, whether its
  neighbours are up or not. The link says where a broadcast goes: on a
  UART the one peer, over UDP the neighbours the transport reaches. So
  every node finds the others the same way, on every link, and a node
  that appears or restarts is found within one period; no node needs to
  know the address of another in advance
  ([ADR-0005](../../decisions/0005-the-protocol-of-datalink.md)).
- A node that hears the beacon of a neighbour not known, or down, keeps a
  place for it with its start number, and **greets** it by a `HELLO`. A
  place greeted that does not come up within `neighbourLostAfter` of its
  last `HELLO` is freed, and nothing is told: it never was up. A beacon
  from a neighbour greeted with the same start greets it again only
  `ackTimeout` or more after its last `HELLO`: until then its answer is
  awaited; past it, the `HELLO` or its answer may be lost.
- A beacon **refreshes nothing**: a neighbour up stays up by what it sends
  to this node, its frames and its `KEEPALIVE`, which test the path its
  frames take; a broadcast does not. A beacon with another start from a
  neighbour up is a restart: the neighbour goes down, which fails its
  frames in flight, and is greeted again.
- A beacon with the start number of the node is its own, come back by the
  loopback of the transport, and ignored. A start number held by another
  place of the link is the same node heard by a second address, and one
  node has one place on a link. So a beacon whose start another place, up
  or greeted, holds is ignored, and counted (`secondAddress`). A greeting
  from a neighbour not up, whose start another place up holds, is ignored
  and counted too: the node stays where it is up. One whose start another
  place only greeted holds takes that place where the node answers from,
  where it is reached: the place moves to its address, or, when the
  greeting has a place of its own, the place greeted is freed. So two
  nodes that meet must have start numbers of their own: one drawn twice on
  a link, 1 in 2³² per pair, leaves the second node out until the first is
  lost.
- A neighbour is **up** once a `HELLO` or a `HELLO_ACK` of the same
  version comes from it, and **down** until then. Two nodes that hear each
  other's beacons at once greet each other at once: the second `HELLO`
  finds the neighbour up, with no frame in flight yet, and is harmless.
- A frame other than a greeting from a neighbour down, or not known, is
  answered by a `NACK`, and a `NACK` puts the neighbour down and greets it
  at once. So an announcement waits for the handshake, and a node that
  restarted quicker than its next beacon is greeted at the first frame
  sent to it, unless it greeted first: its `HELLO` then tells the
  restart. A `NACK` always names the id 0, "not connected": putting the
  neighbour down fails every frame in flight to it, so naming one would
  change nothing, and the ids of a `DATA` use 0 too.
- A neighbour greeted gets no `NACK`: the `HELLO` sent to it tells it
  more, and a `NACK` still in transit when it comes up would put it down
  again. Under load both ways, each side would then go down and greet in
  turn, for as long as both send: one stale `NACK` was enough, on the
  bench.
- The `NACK` of the other frames of the same window find the neighbour
  down, and greet nothing: each `HELLO` makes the other side fail its
  frames in flight.
- A neighbour of another version is **incompatible**: only greetings are
  exchanged with it, with no `NACK`, and the node logs it once. Its beacon
  is not greeted. Its place, as the place of a neighbour down, may go to a
  new neighbour; a place greeted is kept until it is freed, so that two
  nodes heard at once do not take it from each other in turn.
- The ids received from a neighbour, to tell a duplicate, are forgotten
  each time it goes up or down, and after `neighbourLostAfter` with no
  `DATA`. On every way up, not only on a `HELLO`: a node that restarted
  may be put up by the `HELLO_ACK` that answers its greeting; its new ids
  must not be taken for duplicates.
- A `DATA` is sent again every `ackTimeout`, `retries` times at most, then
  it fails: it is dropped and counted. It is never sent again once its
  receiver may have forgotten its id, so it is never delivered twice; the
  timing of each link checks it at compile time
  ([link_timing.hpp](../../../cpp/lib/datalink/include/datalink/models/link_timing.hpp)).
- The window towards a neighbour holds `LinkConfig::window` frames, set
  per link, `MAX_IN_FLIGHT_PER_NEIGHBOUR` by default, 16, and at most
  `MAX_WINDOW`, 63. It takes a new frame only while its id is less than 64
  ids past the oldest in flight to that neighbour. The receiver tells a
  duplicate by a bitmap of the 64 ids below the highest it has: a frame
  stuck while the others are acknowledged would otherwise let the ids in
  flight spread past it, and a retry be taken for new. So the window stays
  below 64, and the manager refuses a window outside 1 to 63 at `init()`.
  The protocol does not change with the window.
- The link layer **measures a round trip** on each `ACK` of a `DATA` sent
  once: the time since its send. A `DATA` sent again is not measured, as
  its `ACK` may answer any of its sends. `roundTrips` of
  `LinkLayerCounters` holds how many were measured, their total, the
  shortest and the longest. The times are those of the turns of the
  thread: on the laptop, the thread wakes on a notify and the clock counts
  microseconds; on the boards, the tick, or the frame received that wakes
  the thread.
- The receiver acknowledges each `DATA` at once, duplicate or not, and
  gives it up only when it is new. Order is not kept: a `DATA` sent again
  arrives after those sent behind it.
- A frame the transport refuses to send is as one it loses: the
  acknowledgement covers it. The link layer counts it
  (`transportRefused`), for every transport. A link may hold a frame
  before it sends it ([The transports](#the-transports)): `flush()` of the
  link layer sends what the link holds, and counts in `transportRefused`
  the frames the transport refused since the last flush, those `send()`
  had answered `OK` included. The manager flushes every link layer at the
  end of each of its turns, so a frame waits at most until the end of its
  turn.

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
nodes tells it appeared. A frame the link layer refuses, its neighbour not
up or its window full, is dropped and counted (`linkRefused`), and `send()`
has already answered `OK`, as it only queues the message. So an `ACKED`
message whose first hop has its window full is lost at its own node: the
reliable delivery fills that window while it drains a backlog, which is
normal traffic for it. A message from a node not heard, or lost, is
dropped and counted, though its hop acknowledged it: the receiver must
have heard the sender before its messages count. Over UDP, a node reaches
only the neighbours it has heard, each by its beacon: no address is known
in advance.

The **relay**: a node gives a message that is not for it to the route of
its destination, with the delivery it came with, and an announcement to
each neighbour up of its other links. Nothing goes back on the link it
came from: a node with one link relays nothing, so the `backend` relays
nothing between drones, and only the `gateway` relays. A relay whose next
hop is down, or whose window towards it is full, drops the message and
counts it: an `ACKED` message through the `gateway` is reliable on each
hop, not from end to end. The relay assumes a tree: it keeps no count of
hops and drops no message seen before.

### The services

A **service** is what runs above the node layer, in the thread of
`datalink`, to help components communicate: the
[reliable delivery](#the-reliable-delivery) is the first one. A
component holds it as a member, not as a base: a component already
inherits `AbsManager`, and a class inherits one stateful class at most
([CPP-16](../../../rules/coding-rules/cpp.md#cpp-16-an-interface-holds-no-state)).

The manager knows a service only by its interface, `AbsDatalinkService`,
and serves it through a port it implements, `AbsDatalinkServicePort`
([The layers](#the-layers)). So the manager does not change when a
helper is added, and holds no code of the helpers it runs:

- It offers each message of an id reserved to `datalink`, other than the
  announcement, to the services in the order they were linked, until one
  takes it; one that no service takes is counted (`notTaken`) and dropped.
  A message goes to each service in turn rather than through a table of
  ids per service: the services are few, and each reads only what it
  serves.
- It tells them of each node that appears, is lost or is forgotten,
  after the node watches, and gives each a turn of its thread.
- Through the port, a service sends to the node layer, asks the room of
  the window of the first hop towards a node, the nodes heard and the
  links of the node, and calls out of `datalink` ([The thread and the lock](#the-thread-and-the-lock)).

A service claims a kind and the id of the message type it serves. A
second service of the same claim, a second sender of a type for
instance, is refused and logged, as a second watch of a type, and is
never called: its sends answer `NOT_LINKED`. A service is linked once it
is whole: the final class links it as the last statement of its
constructor, and unlinks it first in its destructor, so the thread never
calls an object half made or half destroyed.

### The reliable delivery

What must reach a node after a loss of a link, the log lines of a drone
to the `backend` ([QG-3](../../specs/context.md#quality-goals)), the
records of [telemetry](telemetry.md#the-thread-and-its-pass), and what the
`backend` sends to one drone, such as its configuration, goes through the
**reliable delivery**, a service. Each hop retries on its own, but the
`gateway` acknowledges what it cannot send on while the Wi-Fi is down:
the reliable delivery keeps each message at its source until its
destination has it. A record goes to one node, and is freed when that
node acknowledges it. It is the same code on every node.

A node has one sender per message type it sends this way, held by a
component, of the class that fits how it names the destination:

| Sender                | Sends each message to                                                                                                                          |
| --------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------- |
| `ReliableSender<T>`   | The node given at each send, by its identity.                                                                                                  |
| `OneOfTypeSender<T>`  | One node of a type, the first heard, followed when it changes: what goes to the `backend`, whatever its identity, which changes at each start. |
| `EachOfTypeSender<T>` | Every node of a type, each with its own copy: "every drone".                                                                                   |

Each sender holds a **stream** per destination at once:

- A stream numbers the **records** of its destination one after the
  other, and keeps each in a slot its owner gives until the destination
  acknowledges it. A record carries the start number of its sender, its
  number, the oldest number the stream still holds, the id of its type
  and its message.
- A send only copies the record into its stream; the thread sends it. It
  fails when the stream has no slot free, or when no stream is free for a
  new destination, and the caller decides. It fails too for a node not in
  the table of the nodes: a stream opened for it could never be freed, as
  its forgetting is never told. A node lost, but in the table, is a
  valid destination: its stream keeps the record until it is heard again.
- A stream sends while its destination is heard, in the thread of
  `datalink`, into the room of the window of the first hop along the
  route of its destination, which it asks before each record: a backlog
  drains at the pace of the first hop, and a full window is normal
  traffic for it, not a fault. While its destination is not heard, it
  sends nothing and keeps everything.
- A record is due when it was never sent, when it was sent
  `RELIABLE_RETRY` ago and is not acknowledged, and every record held when
  its destination appears, again or restarted. The due records go oldest
  first, the retries with the others, so that the window of the
  destination moves on. None goes `RELIABLE_WINDOW` or more past the
  oldest held: the destination would drop it.
- The records go as `ACKED` messages: each hop already retries, so
  `RELIABLE_RETRY` only covers what a hop dropped, as the `gateway` while
  the Wi-Fi is down.
- A destination forgotten from the table frees its stream, its records
  dropped and counted (`droppedForgotten`), except in `OneOfTypeSender`,
  whose stream keeps them. Else a destination gone for good would hold its
  stream for ever. A node that comes back under a new identity is a new
  destination: the records for the old one are dropped and counted in
  `droppedForgotten` once it is forgotten.
- A stream opened, for a new destination or for one forgotten then known
  again, starts its numbers above every number its sender has used in
  the run. The two ends forget each other apart: a destination that still
  holds its stream of this sender would take new records numbered again
  from 1 for duplicates.
- Each stream keeps its own copy of its records, and a destination that
  does not acknowledge fills its own stream only. A copy shared by the
  streams would save memory on average only: a board reserves its memory
  for the worst case, each destination stuck on its own records, and the
  one node that sends to many, the `backend`, runs on the laptop.

`OneOfTypeSender` has one stream. Its target is the first node of the type
heard, and stays while it is heard. When it is lost and another node of
the type is heard, the stream is re-targeted to that node; a node of the
type that appears while the stream has no target, or a target lost,
becomes the target. A re-target makes every record held due at once to
the new target, whose receiver starts its stream right below the oldest
record held. With no node of the type heard, the records are kept, up to
the slots, and go when one is. Its target forgotten from the table, as
on a drone whose table is full when a new `backend` appears, drops
nothing: the stream keeps every record for the next node of the type. So
a `backend` that restarts with a new identity gets every record not
acknowledged: the old one is lost after `LOST_AFTER`, and the new one
becomes the target. A new node of the type waits at most `LOST_AFTER`
before it is the target: the target changes only once it is lost.

`EachOfTypeSender` opens a stream for each node of its type in the table,
lost ones included, when it is made and when a node appears. A send
keeps a copy in the stream of each node of the type in the table at that
time: a node lost gets it when it is heard again, as a drone behind a
cut of the Wi-Fi of a few seconds. A node that appears later does not get
the records sent before. A node of the type that finds no stream free is
refused and counted, and gets nothing until it appears again with a
stream free.

The receiver, `ReliableReceiver`, one per message type and node, made by
`receiveReliable()` with the method of its owner that takes each record:

- It keeps a stream per sender node: the number up to which it has taken
  everything, and which of the `RELIABLE_WINDOW` records after it are
  taken. A record further ahead, or of a new sender while every stream is
  taken, is dropped and counted, and comes again.
- It delivers each record when it comes, in any order: the hops do not
  keep the order, and a record after a gap waits for nothing, so a retry
  on a hop never stalls the stream.
- It acknowledges the number and the bitmap to the node that sent the
  record, once per `RELIABLE_ACK_PERIOD` at most when something new was
  taken, and again for a duplicate. The sender frees every record either
  covers.
- A record is taken once the method answers that it took it. One the
  method refuses, or of a type no receiver takes on its node, is not
  acknowledged, and comes again. One whose message does not decode is
  counted and taken all the same: sent again, it would never decode.
- A new stream starts right below the oldest number its sender holds, and
  a stream moves up to it, never back: the sender frees only what its
  destination took, so every record held is delivered and none is taken
  for a duplicate. A record of another start of its sender replaces the
  stream.
- A stream is forgotten when its sender is forgotten from the table, not
  when it is lost: heard again with the same start, it goes on, and none
  of its records whose acknowledgement was lost is delivered twice.

So a sender that restarts starts over at its destination, by its new
start number. A destination that restarts with the same identity is lost,
then appears again ([The node layer](#the-node-layer)), and every record
held goes to it at once; those that reach it before it has heard their
sender again are dropped there, and come again after `RELIABLE_RETRY`.
Every record arrives once. The reliable delivery delivers once, in any
order, to a node that acknowledges: a component that needs a node to
answer, a command to a drone for instance, adds its own answer and
timeout.

### The bulk lane

What is too heavy for messages, the samples of
[telemetry](telemetry.md#publishing-and-the-blocks), goes beside the
layers, in blocks of up to `BULK_PAYLOAD_SIZE` bytes, from any node to the
`backend`: `BulkLane`
([bulk_lane.hpp](../../../cpp/lib/datalink/include/datalink/services/bulk_lane.hpp),
[ADR-0012](../../decisions/0012-the-samples-beside-the-layers-of-datalink.md)).
A message costs an envelope, a copy per layer and an acknowledgement per
hop for 200 bytes; a block fills one Wi-Fi frame, and costs a header of
`BULK_HEADER_SIZE` bytes and a share of an acknowledgement. The messages,
the logs and the discovery do not change: they keep the layers above.

The lane is a [service](#the-services) of its manager, whose thread does its
work, but it speaks to the links itself, by the second interface each has,
`AbsBulkLink`
([abs_bulk_link.hpp](../../../cpp/lib/datalink/include/datalink/services/abs_bulk_link.hpp)).
A program declares each link once: its `LinkConfig` gives both sides of the
transport and its times, and the lane reads them from the manager. A link
with no side for the blocks carries none.
It asks the table of the nodes the neighbour that leads to the `backend`,
and follows which blocks came of each start of a node with a window of
numbers
([sequence_window.hpp](../../../cpp/lib/datalink/include/datalink/services/sequence_window.hpp)).

- A lane holds a fixed number of places, given by its program in a
  `BulkBuffers`. The owner of the data takes a place with `open()`, writes
  the block in it, and gives it back with `seal()`: nothing is copied before
  the DMA of the board. Neither takes a lock nor waits.
- **Hop by hop.** Each hop keeps a block until the next one acknowledges it,
  and no longer. The board, short of RAM, holds it for the time of the UART
  only, and the `gateway` for the time of the Wi-Fi.
- **Acknowledgements.** One tells the number below which every block came, a
  bitmap of those above, and the places left. The sender asks for one every
  quarter of its lane, and one goes after `BULK_ACK_DELAY` in any case. A
  block goes again when one sent `BULK_REORDER` blocks later is
  acknowledged, or after the retry time of its link.
- **Back-pressure.** A sender never has more blocks on their way than the
  places its next hop told. When every place of the origin is taken,
  `open()` gives none, and the owner counts what it drops.
- **The window.** A block goes only when fewer than `BULK_WINDOW`
  numbers separate it from the oldest one of its start that may still
  come. A block lost several times then holds back those of its start,
  until it comes or the relay lets go of it. A receiver records no block
  past the window: it counts it with those it has no place for, and
  acknowledges it.
- **Letting go.** The relay with less than a quarter of its places free
  frees the blocks it sent the longest ago, without waiting for their
  acknowledgement: `letGo` of its counters. The acknowledgements of the
  `backend` come late far more often than a block is lost, and a relay that
  waits for them stops the board, which loses its new samples for certain.
  Once no acknowledgement came for `BULK_LATE_ACK`, the link is cut: the
  relay lets go of nothing, and its blocks go again when the link is back.
- **What never comes.** Each block tells how far behind it the oldest block
  still held is. The `backend` counts as `missing` those below it that did
  not come: let go of and lost, or lost with a relay that restarted. The
  owner of the data is told them with the next block of that start it is
  given. So nothing tells the blocks lost that no later one of their start
  follows: the last ones let go of, and those a board held when it
  restarted. The counters of the lane of the `gateway` are logged by nothing.
- Each block is checked at every hop: its payload by a CRC-32, its header by
  its [transport](#the-blocks-of-the-bulk-lane).

The `backend` gives each block once to the owner of the data, as it comes:
a block sent again comes after those that followed it. Its lane takes none
until that owner is there: their sender keeps them meanwhile.

### The counters

`counters()` of the manager gives, from any thread, what each layer
dropped or refused since the manager was made, and what its node layer
relayed for the other nodes
([datalink_counters.hpp](../../../cpp/lib/datalink/include/datalink/models/datalink_counters.hpp)):
per link, the transport, the queue of the thread and the link layer;
then the node layer, and the messages of an id reserved to `datalink`
that no service took. What a sender or a receiver of the reliable
delivery refused or dropped is in its own `counters()`
([reliable_counters.hpp](../../../cpp/lib/datalink/include/datalink/models/reliable_counters.hpp)):
the manager does not know it. Each counter says in its header what it
counts. Four count wider than their name:

- `failedAfterRetries` counts every `DATA` dropped with no `ACK`: after
  its retries, and when its neighbour goes down, restarts or sends a
  `NACK`. `refusedNack` counts those a `NACK` failed, which are in both:
  the counters are not added up.
- `refusedFull` counts the sends a full stream refused, not the messages
  lost: the sink of [diag](diag.md#the-log-of-the-ground) tries its report
  of the lines lost, then the line, so one line lost can count twice; and
  a send of `EachOfTypeSender` counts once per stream that refused it.
- `refusedNoStream` of `EachOfTypeSender` counts each time a node of its
  type appears with no stream free, not the nodes refused.
- `relayed` counts each message of another node given to the route of a
  node other than this one, once per route, those its link refused
  included, which `linkRefused` counts too. The announcements forwarded
  are not counted: it stays still while the nodes send nothing.

A transport counts `droppedMalformed`, the datagrams whose frames do not cut,
and `droppedOversize`, the encoded frames or datagrams too long. `roundTrips` of the
link layer is not a loss: it holds the round trips it measured.

Nothing is logged per frame or per message: anything on the network can
send to the port of the discovery, and a log per frame would flood the
log and, from a drone, the ground. `datalink` logs a node appeared, lost
or restarted, a neighbour of another version, the table full, a second
watch of a type or service of a claim, and what fails at start-up. The
counts go to the ground with the telemetry, not to the log: the program of the
drone publishes them as groups of
[telemetry](telemetry.md#the-counters-of-datalink).

### The thread and the lock

`DatalinkManager` does all its work in the thread of an active object of
`act_ao`, which the program owns: the manager is given it as an
`act::ao::AbsActiveObject<DatalinkWakeUp>`, of which it is the handler, as
[imu](imu.md#the-active-object) and [baro](baro.md#the-active-object) are.
The one message, `DatalinkWakeUp`, carries nothing: each `handle()` is a
turn
([datalink_wake_up.hpp](../../../cpp/lib/datalink/include/datalink/types/datalink_wake_up.hpp)).
`send()`, a send of a reliable sender and a frame from a link only queue
what they bring and wake the thread: they return at once, whatever the
links. A link with no thread of its own wakes it by `onReceiveDue()`, from
the interrupt of its port: the wake-up is an atomic flag and a post, which
an interrupt may make. The `act::timer::Timer` of the tick, on the system
clock the manager is given, wakes it every `TICK_PERIOD` too.

Each turn first has each link give what it received, `receivePending()`,
with the lock released: a link with no thread of its own gives its frames
there, which are queued as any other, and wake the thread once more; the
others do nothing. Then it gives the frames received to their link layer,
the messages sent to the node layer, a turn to each service, where the
reliable delivery sends its records due and its acknowledgements, then
runs every layer, if a frame waited or half a tick passed since it last did:
the header of the manager says the order. The bulk blocks wake the thread
far more often than the layers have something due. The thread
wakes at each tick, not at the next time the layers return: a deadline
waits at most one tick.

One wake-up at most waits in the object. A wake-up sets an atomic flag and
posts only when the flag was clear; the turn clears it first, so a wake-up
during a turn makes exactly one more turn, and the wake-ups before a turn
make that one turn. The object holds `DatalinkManager::QUEUE_CAPACITY`
messages, two: the one handled and the one that waits. A post refused,
which the object counts, clears the flag again, so the next wake-up posts
and `datalink` does not stall.

The lock, an `act::os::Mutex`, guards what the thread shares with the
other threads. The thread holds it while it runs the layers and the
services, and releases it around each call out of `datalink`: a frame given to a
link, a log, a watch, a call of a service out of `datalink`. So a watch
may use the manager, and a log of `datalink` in its own thread goes
through the sink of `diag` that sends to the ground, back into a sender
of the same manager, with no deadlock.

A service runs with the lock held, and the lock is not recursive, on any
node. So a service calls a component, the method of a receiver for
instance, and writes a log, only through `callUnlocked()` of its port,
which releases the lock around the call: a log written with the lock held
would wait for ever in the sink that sends it to the ground, which takes
the lock. Its questions on the table of the nodes go through the calls of
the port made for a caller that holds the lock. The lock is released too
while a service gives a frame to a link: across either, the other threads
may have changed what they write under the lock, and the service reads it
again. A send of a reliable sender, from the thread of its component,
takes the lock through `runLocked()` of the port, keeps the record,
releases the lock and wakes the thread. The port says where each of its
calls may be made
([abs_datalink_service_port.hpp](../../../cpp/lib/datalink/include/datalink/services/abs_datalink_service_port.hpp)).

The program makes the object before the manager, which posts to it until
its tick is gone, and destroys it after. `init()` starts the links, then
the tick, then wakes the thread once; the program starts the object once
`init()` succeeded. An object that does not start is the failure of the
program, not of `init()`: on the laptop, its `start()` throws
`std::system_error`, which the program catches in its own file. The
layers start in the first turn, and their first beacons find the links
started. A frame a link gives before that turn is queued for it.

A watch or a service may be in a call of the thread with the lock
released, so the thread cannot wait for one that is being destroyed.
The program stops the manager, then the object, before their owners are
destroyed, and never from the thread, so never from a watch. `stop()`
stops the tick, then the links; the stop of the object then runs the
turn already asked, on links stopped, which refuse what it sends, and
returns once the thread ended. On the laptop, a `UdpLink` stopped logs
that refusal once.

### The memory

The program gives the manager its memory, a `DatalinkBuffers` of the
capacities it chooses
([datalink_buffers.hpp](../../../cpp/lib/datalink/include/datalink/models/datalink_buffers.hpp)),
and the owner of each sender and receiver of the reliable delivery gives
it its own, held by value; nothing is allocated
([CPP-7](../../../rules/coding-rules/cpp.md#cpp-7-no-dynamic-allocation-on-a-board-once-started)):

- a sender, a `ReliableSenderBuffers` of streams, one per destination at
  once, each of the same number of slots
  ([reliable_sender_buffers.hpp](../../../cpp/lib/datalink/include/datalink/models/reliable_sender_buffers.hpp)):
  one stream for `OneOfTypeSender`, as many as the nodes it sends to at
  once for the others;
- a receiver, a `ReliableReceiverBuffers` of streams, one per node that
  may send to it, freed only when that node is forgotten from the table
  ([reliable_receiver_buffers.hpp](../../../cpp/lib/datalink/include/datalink/models/reliable_receiver_buffers.hpp)):
  on the `backend`, the nodes of its table.

The program of each node holds its own capacities. The table of the
`backend` holds 100 nodes at least, 50 `flight-controller` and 50
`gateway` ([QG-4](../../specs/context.md#quality-goals)); the table of a
drone, its `backend`, its `gateway`, and room to spare. A node that
relays, and the `backend`, receive the window of each neighbour at once:
their queue of the frames received is larger than the default.

The storage of a link layer is sized for the window of its link: a slot
costs about 300 bytes per neighbour, about 19 KB in all at a window of 63.
The program of each node sizes it for the windows of its links. The nodes
of the speed test size it, and their queue of the frames received, from
the largest window they hold: the queue, two windows of frames, is about
33 KB in all at 63. Against the default window of 16, a window of 63 costs
about 40 KB more for both, on the module. The speed test class takes that
largest window as a template parameter, which defaults to the larger of
`SPEED_TEST_UDP_WINDOW` and 16, so the boards pay for 16 by default. The
relay keeps a window of 16 on both its links for that RAM. The flight
controller board runs no UDP link: its speed test holds a window of 16
whatever `SPEED_TEST_UDP_WINDOW`, and pays nothing for it. These figures
are estimated from the sizes of the storage, not measured on a board.

On the flight controller board, a record held takes 216 bytes. Of the RAM
of its program, `flight-controller-board`, about 54 900 bytes are for what
is not telemetry, the components that publish to it, `esc` and `motor`;
[telemetry](telemetry.md#the-memory-on-the-board) says what they add and the
total. In those, from the sizes of its symbols in the ELF:

| Part                                                                                                      | RAM          |
| --------------------------------------------------------------------------------------------------------- | ------------ |
| `DatalinkBuffers<1, 16, 1, 16, 32>`: 16 nodes, 32 frames received, 16 outgoing, 16 in flight, 1 neighbour | 19 400 B     |
| The 64 slots of the lines of its `GroundLogSink`, and its stream                                          | 13 896 B     |
| `Usart1Link` and its port: the rings, the decoder                                                         | 7 680 B      |
| The active object of `datalink`, with its 4 KB stack                                                      | 4 288 B      |
| `DatalinkManager`                                                                                         | 1 488 B      |

So the node of one link, its buffers, link, object and manager, takes
about 32.9 KB. The [bulk lane](#the-bulk-lane) comes on top, 1 512 bytes a
place and 536 for the lane: telemetry counts it.

The program of the Wi-Fi module, `gateway`, runs the buffers of two
links, 16 nodes, 4 neighbours each, a window of 16 on both links, 64
slots for its lines, and 40 places for the bulk blocks it relays, 61 KB.
Its image holds 198 412 bytes of static DRAM (31 268 of data, 167 144 of
`.bss`) and 73 216 bytes of IRAM; the image is 943 248 bytes, 10 % of its
1 MB application partition free. These come from
`riscv32-esp-elf-size -A gateway.elf` in `cpp/build/esp32c3` (the build
writes no map file for `esp_idf_size`): `.dram0.data` and `.dram0.bss`, the
two `.iram0` sections, and the size of `gateway.bin`, which the build prints.
They are those of the build of 2026-12-29. It logs the heap free
at its start, once the Wi-Fi and `datalink` run: 56 320 bytes on the
bench. Relaying a megabyte a second, it falls to 12.5 KB at the lowest: the
Wi-Fi frames the driver holds are on it, 28 of 1.6 KB at the most, by
[sdkconfig.defaults](../../../cpp/node/esp32c3/sdkconfig.defaults).

The log of a line through `GroundLogSink` runs in several tasks: the
start-up task and `app_main()` of each program, the threads of `datalink`
when it logs, and `sys_evt` of ESP-IDF, which logs the events of the
Wi-Fi. The stacks hold it. Measured on the bench, each board reset with the
`backend` connected, so that `datalink` logged a node lost and appeared
through the sink:

| Board                   | Task                               | Stack      | Left free, at the least |
| ----------------------- | ---------------------------------- | ---------- | ----------------------- |
| Flight controller board | Start-up task                      | 1024 words | 685 words               |
| Flight controller board | Thread of `datalink`               | 1024 words | 470 words               |
| Wi-Fi module            | `app_main()`, which returns        | 3584 bytes | 2240 bytes              |
| Wi-Fi module            | Thread of `datalink`               | 3584 bytes | 1224 bytes              |
| Wi-Fi module            | Task of `EspUartLink`              | 3584 bytes | 3044 bytes              |
| Wi-Fi module            | Task of `EspUdpLink`               | 3584 bytes | 2488 bytes              |
| Wi-Fi module            | `sys_evt` of ESP-IDF, "connected"  | 2304 bytes | 1376 bytes              |

The tasks of the module, but `app_main()`, were measured while it relayed a
megabyte a second. On the board, the thread of `datalink` was measured before
it read the UART too; what it leaves since is in [Variants](#variants). The start-up task of
the board was measured without telemetry and the components that publish to it;
what it leaves with them is in
[telemetry](telemetry.md#the-memory-on-the-board).

The path of a line through the sink, estimated rather than measured, takes
about 750 bytes of stack on top of the `LogStream` of the log: the sink
itself, the sends of `datalink`, and the encoding of the record.

### The values

The periods, the sizes and the ids reserved to `datalink` are in
[datalink_constants.hpp](../../../cpp/lib/datalink/include/datalink/constants/datalink_constants.hpp),
and the times of the links of each transport, which its program gives
with each link, in
[link_timings.hpp](../../../cpp/lib/datalink/include/datalink/constants/link_timings.hpp).
Every time is on the system clock ([concepts](../concepts.md#time)): an
accelerated or paused simulation does not touch them.

| Value                         | Why                                                                                                                                                           |
| ----------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `ackTimeout`                  | Longer than a round trip on the transport, with the window of the link queued on each way.                                                                    |
| `retries`                     | A few, as the layers the design follows ([ADR-0005](../../decisions/0005-the-protocol-of-datalink.md)); a frame lives `ackTimeout` x (`retries` + 1) at most. |
| `keepaliveAfter`              | Several heartbeats before `neighbourLostAfter`.                                                                                                               |
| `neighbourLostAfter`          | Longer than the life of a frame, so its duplicates are forgotten only once it cannot come again.                                                              |
| `beaconPeriod`                | A node that appears or restarts is found within one period; the beacons of a link up, a few bytes each, cost a UART next to nothing.                          |
| `bulkRetry`                   | The wait before a bulk block with no acknowledgement goes again; `link_timings.hpp` says what that of each transport covers.                                  |
| `ANNOUNCE_PERIOD`             | A drone seen on the ground less than 2 s after its power-up ([QG-3](../../specs/context.md#quality-goals)), with room for the Wi-Fi to join.                  |
| `LOST_AFTER`                  | Several periods of announcement: one announcement lost does not lose a node.                                                                                  |
| `RELIABLE_RETRY`              | Longer than a frame lives on every hop: it only covers what a hop dropped.                                                                                    |
| `RELIABLE_ACK_PERIOD`         | Few acknowledgements, even with many records.                                                                                                                 |
| `RELIABLE_WINDOW`             | Above what the hops hold in flight, so a record is dropped only past a real loss; the 64 numbers a `SequenceWindow` follows.                                  |
| `TICK_PERIOD`                 | A deadline of a layer waits at most one tick, small beside the times of the links.                                                                            |
| `MAX_IN_FLIGHT_PER_NEIGHBOUR` | The default window of a link. Below the 64 ids a receiver tells apart.                                                                                        |
| `MAX_WINDOW`                  | The largest window of a link, 63: below the 64 ids a receiver tells apart.                                                                                    |
| `UDP_DATAGRAM_SIZE`           | Below the 1472 bytes of a UDP payload in one Wi-Fi frame, so a datagram is not cut.                                                                           |
| `ONE_FRAME_DATAGRAM_SIZE`     | One frame, `FRAME_SIZE` + 2: a datagram of one frame per datagram, as before the packing.                                                                     |
| `PAYLOAD_SIZE`                | A message, in an envelope, in a frame, in the buffers of every node.                                                                                          |
| `RELIABLE_PAYLOAD_SIZE`       | A message, in a record, in the payload of an envelope.                                                                                                        |

## Links

The contract of the links between the containers that carry the drone
data ([containers](../containers.md#links)), decided by their components:
`datalink` at both ends. Agreed, both ends being in this repository.

| Link                                    | Transport                                                                                                                                                                                                                     | Neighbour                                                                                                         |
| --------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------- |
| `flight-controller` `sim` - `backend`   | UDP on the laptop, by `UdpLink`.                                                                                                                                                                                              | `127.0.0.1` and the port of the data of the sender, found by its beacon: no port is known in advance.             |
| `flight-controller` `board` - `gateway` | UART, 8N1, no flow control, framed, at `QUADRILLE_DATALINK_UART_BAUD` of [default.cmake](../../../cpp/config/default.cmake), 10.5 Mbaud, which both programs take; by `Usart1Link` on the board, `EspUartLink` on the module. | None: one at each end.                                                                                            |
| `gateway` - `backend`                   | UDP on the Wi-Fi network, by `EspUdpLink` on the module, `UdpLink` on the laptop.                                                                                                                                             | The address and the port of the data of the sender, found by its beacon: no address nor port is known in advance. |

### The transports

A transport gives only whole, intact frames, each with its neighbour
([abs_link.hpp](../../../cpp/lib/datalink/include/datalink/services/abs_link.hpp)).
How it checks them is its own, and it counts what the link itself drops:

- **On a byte stream**, a UART: a frame is sent as
  `COBS(frame || CRC16) || 0x00`, the CRC over the frame, big-endian,
  before COBS
  ([stream_frame.hpp](../../../cpp/lib/datalink/include/datalink/utilities/stream_frame.hpp),
  [crc16.hpp](../../../cpp/lib/datalink/include/datalink/utilities/crc16.hpp)).
  The decoder takes the bytes in any chunks; any `0x00` ends an encoded
  frame, so one cut or garbage is dropped at the next delimiter. One that
  fails COBS or the CRC, or holds more than `FRAME_SIZE`, is dropped and
  counted, with no answer: the link layer sends it again.
  A UART also counts the bytes it lost before its decoder, where the link
  can tell it (a FIFO or a ring full, an overrun) and the errors of its line (framing, noise,
  parity); a link that has none counts 0.
- **Over UDP**: a datagram holds several frames, checked by the checksum of
  UDP: no CRC is added. The stack that receives a damaged one drops it,
  uncounted: that of the laptop, and lwIP on the module, by an option of
  [sdkconfig.defaults](../../../cpp/node/esp32c3/sdkconfig.defaults).
  - A datagram is the format byte `0xB1`, then the frames, each its length
    on one byte, 1 to `FRAME_SIZE`, then its bytes. A frame stays at most
    `FRAME_SIZE`, so a message relayed to a UART still fits. Every datagram
    of frames has the format byte, a broadcast included; a
    [block](#the-blocks-of-the-bulk-lane) or its acknowledgement goes alone,
    without it. No old format is kept: a node of the old format and a node of
    the new one ignore each other, each counting the other's datagrams as
    malformed. A datagram whose frames do not cut, the last one cut or a
    length of 0 or past `FRAME_SIZE`, is dropped whole, counted once in
    `droppedMalformed`, and gives no frame. A datagram longer than its
    receiver takes is dropped, counted in `droppedOversize`, and logged once
    per second at most, whatever arrives between.
  - A link packs the frames sent to one neighbour into one datagram it
    holds. It sends that datagram when the next frame does not fit, when
    the next frame is for another neighbour, and at `flush()`, which the
    manager calls at the end of each turn. A broadcast, the beacon, goes
    alone in its datagram, at once. A link holds one datagram only: frames
    to two neighbours in turn make a datagram each time the neighbour
    changes.
  - The size of a datagram is a parameter of each UDP link:
    `UDP_DATAGRAM_SIZE`, 1400 bytes by default, below the 1472 bytes of a
    UDP payload in one Wi-Fi frame. A link of exactly
    `ONE_FRAME_DATAGRAM_SIZE`, `FRAME_SIZE` + 2, holds one frame per
    datagram, small ones included: the behaviour before the packing, the
    baseline of the bench. A receiver takes up to 1400 bytes of frames,
    whatever its sender packs to. `UdpLink` also takes a block, of 1472 bytes
    at most; `EspUdpLink` takes no datagram above 1400 bytes, and only sends
    such a block.
  - `stop()` drops the datagram held, and counts its frames as refused at
    the next `flush()`.
  - Each link has two sockets. The socket of the **discovery** is bound to
    the port of the discovery, `QUADRILLE_DATALINK_PORT` of
    [default.cmake](../../../cpp/config/default.cmake), on every address,
    shared by every link of a machine (`SO_REUSEADDR`); it only receives,
    and each link of the machine gets every broadcast. The socket of the
    **data** is bound to a port the system picks; it sends every frame and
    every broadcast, and receives the frames sent to its link. A beacon
    leaves from the port of the data, so the address it comes from is the
    neighbour, where the frames go. No frame is sent to the port of the
    discovery: in unicast, one socket of the machine only would get it.
  - On the laptop, a broadcast goes to the broadcast address of each IPv4
    interface up that has one, read from the system at each broadcast, and
    to `127.255.255.255`, for the links of the laptop itself. Not to
    `255.255.255.255`, which leaves by the interface of the default route
    only, a VPN maybe: the network of the drones would not get it.
  - So a link of the laptop hears another of the laptop once per interface,
    each copy from the address of that interface. A datagram from an
    address of the laptop is named as from `127.0.0.1`, with its port: one
    name makes the copies one neighbour, whose beacons after the first
    change nothing ([The link layer](#the-link-layer)). Named by their
    addresses, two links of the laptop would see each other at the address
    each answers from, which the routes pick for each, and might never
    agree. It names a neighbour; it does not change how it is found. The
    addresses of the laptop are read at each broadcast, and again, at most
    once a second, when a datagram comes from an address not among them.
  - On the Wi-Fi module, a broadcast goes to `255.255.255.255`: the module
    has one interface, the Wi-Fi.

### The frames of the link layer

A frame starts with its kind, a byte
([link_kind.hpp](../../../cpp/lib/datalink/include/datalink/types/link_kind.hpp)).
The start number is big-endian.

| Kind          | Bytes after the kind                              | Answer                                                                                          |
| ------------- | ------------------------------------------------- | ----------------------------------------------------------------------------------------------- |
| `HELLO`       | The version of the protocol, the start number (4) | `HELLO_ACK`, whatever the version.                                                              |
| `HELLO_ACK`   | The version of the protocol, the start number (4) | None.                                                                                           |
| `BEACON`      | The version of the protocol, the start number (4) | None. Broadcast; a neighbour not up, or restarted, is greeted by a `HELLO`.                     |
| `DATA`        | The id, then the envelope                         | `ACK` with the same id, duplicate or not; `NACK` from a receiver to which the sender is down.   |
| `DATA_NO_ACK` | The envelope                                      | None; `NACK` from a receiver to which the sender is down.                                       |
| `ACK`         | The id acknowledged                               | None.                                                                                           |
| `NACK`        | 0: the receiver is not connected                  | None. Puts a neighbour up down, failing every `DATA` in flight to it, and greets it.            |
| `KEEPALIVE`   | None                                              | None; `NACK` from a receiver to which the sender is down.                                       |

The version is the byte after the kind of a greeting and of a beacon in
every version of the protocol, so that a node of another version is told
apart, and refused. The current one is `PROTOCOL_VERSION`. A frame of an unknown
kind or of a wrong size is dropped and counted.

### The blocks of the bulk lane

The kinds `BULK` and `BULK_ACK` are not for the link layer: a link gives
them to the lane. Their headers, all numbers little-endian, are in
[bulk_codec.hpp](../../../cpp/lib/datalink/include/datalink/utilities/bulk_codec.hpp).

- On a UART, the header of a block is encoded as a frame is, with COBS and
  a CRC-16, and one `0x00` more before it; the payload follows it raw, its
  size being in the header. The payload has no delimiter at its end: after a
  damaged header the decoder reads it as encoded frames, and after a byte of
  it lost, it takes the next byte of the line for its last one. The `0x00`
  before the next header ends the first, and is the byte taken in the second:
  such a fault costs its block only, which goes again. Several bytes lost at
  once cost the next block too, and a frame of the link layer that comes right
  after the block is dropped with it.
- Over UDP, a block is alone in its datagram, the header then the payload,
  with no format byte: its kind tells it apart. The checksum of UDP covers
  both; `EspUdpLink`, which makes the Wi-Fi frame of a block itself, writes it too.

### The envelope and the ids

The envelope of a message, in a `DATA` or a `DATA_NO_ACK`, holds its
source, its destination, one node by its identity or every node of a
type, the id of its message type, and the message
([datalink.proto](../../../cpp/lib/datalink/proto/datalink.proto), with
its sizes in
[datalink.options](../../../cpp/lib/datalink/proto/datalink.options)),
encoded by nanopb. An envelope that does not decode is dropped and
counted. The messages of `datalink` itself, the announcement, the record
of the reliable delivery and its acknowledgement, are in the same
`.proto`.

Every id of a message type is in the registry of the ids,
[message-ids.txt](../../../cpp/config/message-ids.txt), with the component
that owns it, and set in the `.options` of its message by the `msgid`
option of nanopb; [build](../../process/build.md#message-ids) says how
the registry is checked. The ids 1 to 15 are reserved to `datalink`, and
`send()`, the watches, the senders and the receivers of the reliable
delivery take only the ids above.

## Limitations

What caps the throughput of each path of the speed test
([Variants](#variants)), as the bench measured it: the Wi-Fi of an access
point at home, channel 6, a signal near -65 dBm; the window and the
datagram size as committed, unless said. A throughput counts
`RELIABLE_PAYLOAD_SIZE` bytes per record. From one run to the next, it
varies by about 6 % on `WIFI` and 15 % on `CHAIN`. These runs were made
with the UART at 921600 baud, before the bulk lane, and were not made again.

`WIFI`, from the module to the ground, with the mean round trip of the link
layer of the module:

| Window | One frame per datagram     | 1400 bytes                        |
| -----: | -------------------------- | --------------------------------- |
|     16 | 51 KB/s, round trip 49 ms  | 186 to 198 KB/s, round trip 14 ms |
|     32 | 44 KB/s, round trip 96 ms  | 194 KB/s, round trip 23 ms        |
|     63 | 20 KB/s, round trip 114 ms | 219 to 228 KB/s, round trip 39 ms |

- With one frame per datagram, the packets per second cap: a bigger window
  fills the queues, and its sends again take the bandwidth; at 63, 1079
  `DATA` failed after their retries.
- With 1400 bytes, the throughput is four times higher at 16, and barely
  grows with the window: the reliable delivery caps it. A stream holds
  `RELIABLE_WINDOW` records, acknowledged once per `RELIABLE_ACK_PERIOD` at
  most: 64 records per 50 ms, about 245 KB/s. At 63, 228 KB/s is 64 records
  every 54 ms, and the sender found its stream full almost the whole run.
- From the ground to the module: 196 to 202 KB/s at 16, 205 to 212 at 63.
- Both ways at once, at 16 or 63: the ground sends at 191 to 215 KB/s, the
  module at 94 to 98 KB/s only. TBD: why the module sends half as fast
  while it receives; no run measured it apart.
- A window of 63 on the module: its free heap at the start of the test
  falls from 152 KB to 112 KB, and to 52 KB at its lowest with one frame
  per datagram.

`CHAIN`, a window of 16 on each hop:

- From the board to the ground: 26 to 31 KB/s, while the UART alone, path
  `UART`, carries 62 to 71 KB/s, 82 to 94 % of its theoretical 75 KB/s, and
  the UDP hop about 190 KB/s. The UDP link of the relay fills its window of 16 during
  the peaks of its round trip, up to about 105 ms, and the relay drops the
  record, about 80 a run: each one holds its stream until
  `RELIABLE_RETRY`, 1 s later ([Risks](#risks)). With a window of 63 on
  that link, a trial not kept, the relay drops none and the way carries 54
  to 57 KB/s; the free heap of the module at the start of the relay falls
  from 147 KB to 118 KB.
- From the ground to the board: 11 to 13 KB/s, by the same drops into the
  UART of the relay, 627 to 679 a run.
- Both ways at once: 21 KB/s from the board, 46 KB/s with the window of 63
  on the relay, and 11 KB/s from the ground.

The [bulk lane](#the-bulk-lane), from the board to the ground through the
`gateway`, measured on the bench by `telemetry-load-check`
([tests](../../process/tests.md#manual-tests)) on 2026-12-29, 7 groups of 71
channels at 1000 Hz, 994 KB/s of counts, a KB being 1000 bytes:

- On a laptop that does nothing else, 15 to 41 samples of 442 000 lost over 60 s,
  in two runs, and 18 to 32 in four of 20 to 25 s; no block missing. With 4 groups,
  568 KB/s, none is lost over 30 s, the laptop busy or not.
- The recording at 994 KB/s wants a quiet laptop: 327 blocks of 15 738 were
  missing in one run of two with all its cores busy, 167 and 12 in two runs
  while it compiled. Three runs of 120 s before the last changes of the lane,
  the load of the laptop not known, lost 0.2 to 0.6 % of the samples.
- Recorded by the `backend` in its file, `flight-controller-board` with every
  group at 1000 Hz: no sample missing over 27 s.
- The UART caps it: 10.5 Mbaud is the fastest of USART1, a sixteenth of the
  clock of the processor, and this load takes 98 % of the line. 72 channels
  take all of it, and lose samples without end.
- The processor of the module comes next, 23 to 24 % free, the checksum of UDP
  taking 1 to 2 %. Most of its time goes to the code its 16 KB of cache do not
  hold, not to a computation. So the whole of datalink is optimised on it, a
  block goes to the Wi-Fi driver in a Wi-Fi frame made by `EspUdpLink`, past
  lwIP, the UART is read once for several blocks while it is busy, and
  [sdkconfig.defaults](../../../cpp/node/esp32c3/sdkconfig.defaults) says the rest.

## Rules not followed

- [CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected):
  `send()` and the sends of the reliable senders log none of their
  failures, as a log would come back into them through the sink of `diag`
  that sends to the ground. They return them, and their caller logs them
  when it can. What
  the layers drop is counted, not logged
  ([The counters](#the-counters)).
  `readHardwareIdentity()` of each board does not log its failure either:
  it is a free function with no logger, and returns the reason, which its
  program logs.
- [CPP-7](../../../rules/coding-rules/cpp.md#cpp-7-no-dynamic-allocation-on-a-board-once-started):
  on the Wi-Fi module, `EspUdpLink` goes through the sockets of lwIP,
  which allocates in its own code, a buffer for each datagram sent or
  received, and its sockets at each `start()`. The link waits on them with
  `lwip_select()` rather than the `select()` of ESP-IDF, which allocates at
  each call; its task, its stack and its buffers are its own, and it
  allocates nothing itself.
- [ADR-0002](../../decisions/0002-freertos-on-the-flight-controller.md):
  `datalink` is called from any thread, as a low layer, yet has a thread
  of its own per node, as `time` has. Its periodic work, the beacons,
  the retries, the announcements, the losses and the reliable delivery, has
  no caller to run in, and `send()` returns without waiting for a link.

## Risks

- The reliable delivery caps the throughput of `WIFI`, and the window of 16
  of the relay towards the ground caps that of `CHAIN`
  ([Limitations](#limitations)).
  TBD: whether to raise them, by a shorter `RELIABLE_ACK_PERIOD` or a
  larger `RELIABLE_WINDOW`, and by a window of 63 on the UDP link of the
  relay; blocked by the owner's choice, and by the RAM of the real
  `gateway`.
- A round trip past `ackTimeout` is measured only when the turn that sends
  its `DATA` again comes late, and the sends again of a large window are
  not counted: a window of 32 or 63 under the packets shows only through
  `roundTrips`, `duplicates` and the throughput.
  TBD: a counter of the `DATA` sent again, and `ackTimeout` as a setting of
  the speed test, so that a run past 100 ms can be told from a run with a
  longer timeout.
- A node of the old format of UDP and a node of the new one ignore each
  other, counted in `droppedMalformed`: every node of a network is built
  again.
- A frame held in a datagram waits until the end of its turn, and is lost
  with it if the link stops first: `stop()` drops the datagram and counts
  its frames as refused.
- With two `backend` on the same network, a `OneOfTypeSender` of a drone
  sends to the first heard, and moves to the other only once it is lost:
  the records of the drone are split between the two. The system has one
  ground ([context](../../specs/context.md#actors)).
- An `ACKED` message sent by `send()` is reliable on each hop only: a
  component that needs more sends through the reliable delivery, towards
  any node. A relay whose next hop is down, or whose window towards it is
  full, drops it: an `ACKED` message relayed while the next hop is down is
  lost. The scenario of the checks of the boards therefore sends its
  acknowledged messages before the hop goes down, and before the records
  fill the window of the relay.
  The reliable delivery sends its records again, at the cost of a
  `RELIABLE_RETRY` each: in the unit tests, the drain after a hop down 3 s
  takes 1.35 s, or 11 s when the `gateway` runs its turn after the
  `backend`, its window full of frames it then drops. The way from the
  ground of the speed test on `CHAIN` meets it at each window of records:
  in its unit test, where the UART is the narrower hop, it takes about
  four times as long as the other way; on the bench too, where the UART is
  the narrower hop, it carries 11 to 13 KB/s against 26 to 31
  ([Limitations](#limitations)).
  TBD: whether the relay holds a frame until its next hop has room, or
  takes the acknowledgements before the frames in a turn; blocked by the
  owner's choice, and by the timing of the real `gateway`.
- An `ACKED` message sent while the window of its first hop is full, as
  while the reliable delivery drains a backlog, is dropped at its own node,
  counted in `linkRefused` and `refusedWindowFull`, though `send()`
  answered `OK`. TBD: whether `send()` holds such a message, or refuses it,
  as a back-pressure at the origin; blocked by the owner's choice, with the
  relay above.
- The relay assumes a tree, only the `gateway` relaying: a cycle of relays
  would carry a message round and round. TBD: a count of hops, or the
  messages seen dropped; blocked by the owner's choice.
- The bench saw the links go down and up under load both ways, from one
  stale `NACK`: `WIFI` both ways took 41 s (run 08) against 6.4 s one
  way, and one `CHAIN` run at 2 Mbaud failed. A side greeted that sends no
  `NACK` stopped it on the bench (run 23); the `HELLO` sent again on a
  beacon came after, and only the unit tests check it. TBD: the speed
  tests of `WIFI` and `CHAIN` both ways run again; blocked by the boards.
- A neighbour that restarts quicker than `neighbourLostAfter` is seen by
  its beacon, by its `HELLO`, or by the `NACK` its first frame gets: a
  `HELLO_ACK` lost makes it send `HELLO` again, which fails the frames in
  flight on the other side. A `HELLO` lost leaves its place greeted until
  the next beacon of the other side `ackTimeout` or more after it, or
  until `neighbourLostAfter` when those beacons are lost too; meanwhile
  the frames of the other side get no answer. A `HELLO_ACK` only late,
  past `ackTimeout` under load, gets a `HELLO` sent again too: the other
  side, already up, fails its frames in flight once more.
- A node that beacons and never answers, its table full or the frames
  sent to it lost, keeps its place greeted: each of its beacons past
  `ackTimeout` greets it again. A table full of such places leaves a new
  node out, where a place freed after `neighbourLostAfter` gave it a
  chance.
- After a `NACK` greets a place with the old start of its neighbour, a
  beacon with a new start that comes before the `HELLO_ACK` greets it
  again: the neighbour, already up, then fails its first frames in flight.
  On a UART only, and only when the first beacon of the restart was lost;
  the reliable delivery sends again what failed.
- The first messages of a node to a node that has not heard it yet are
  dropped; a record relayed just as a link comes back, or sent to a node
  that just restarted, may reach it before it hears the sender again, and
  comes again after `RELIABLE_RETRY`.
- The records reach their destination out of order: the log file of the
  ground holds them in the order they arrived, and the display time of
  each line sorts them.
- A record taken by a destination that stops before its acknowledgement
  goes is delivered again to the next one, the `backend` that follows it.
  A late record of an old start of a sender replaces the stream of the
  new start, whose records still held are then delivered again. TBD:
  whether a stream ignores a start older than its own; blocked by the
  owner's choice.
- A receiver that forgets a sender (the sender lost, the table full, a new
  node takes its place) can deliver again the records it took but whose
  acknowledgement was lost, once that sender is heard again.
- A node of its type that finds no stream of an `EachOfTypeSender` free
  gets nothing until it appears again, even once a stream is freed: the
  sender opens a stream only when a node appears. TBD: whether a stream
  freed goes to a node refused; blocked by the owner's choice.
- An id of the registry used by two `.proto` is caught by its check only
  if the check runs. The check reads a `msgid` alone on its line of a
  `.options`: one written with other options on the same line is not
  seen.
- A random identity could collide with another; at 64 bits and 100 nodes,
  the odds are negligible.
- A watch or a service is called in the thread of `datalink`: destroyed
  while the manager runs, it is used once gone. On a board, the owners
  live as long as the program.
- On the flight controller board, an assertion of `datalink` that fails,
  or an index out of range, stops the board in an endless loop, its
  interrupts on, with no watchdog
  ([startup.cpp](../../../cpp/node/stm32f405/startup.cpp)). TBD: what the
  board does on such a fault in flight; blocked by the owner's choice.
- On the flight controller board, the DMA overwrites the receive ring
  when the thread of `datalink` is too late, a turn longer than half the
  ring, 1 ms at 10.5 Mbaud. The port counts such a lap, in `lostBytes`
  of `Usart1Link`, but for a lap by less than half the ring, which only
  the CRC of the encoded frames cut shows ([uart](uart.md#risks)).
- On the Wi-Fi module, the interrupt of the UART runs from flash, not from
  IRAM: while the flash cache is off, a flash write of the future
  `gateway` can overflow the 128-byte FIFO.
- On the flight controller board, the receive stream stops for good on a
  DMA transfer error: its error interrupt is not enabled
  ([uart](uart.md#risks)).
- The UART runs at 10.5 Mbaud, twice the 5 Mbaud the datasheet of the
  ESP32-C3 gives, its divider set by the registers. Over the wires of the
  bench, 10 minutes both ways lost no byte. Loose wires lose bytes, shown as
  `droppedCrc`, and at 2 Mbaud already on an earlier bench. 5.25 Mbaud
  carries half as much, just above the datasheet.
- At a megabyte a second, the module holds the 2.4 GHz band a large part of
  the time, beside the receiver of the radio control, on the same band.
  TBD: the range of the radio control with the telemetry at full rate;
  blocked by a test with the drone.
- `EspUdpLink` sends the bulk blocks by `esp_wifi_internal_tx()`, a private
  call of ESP-IDF, and `EspUartLink` reads the descriptors of the DMA itself,
  as the driver of ESP-IDF stops for good when two of them end in one
  interrupt: an update of ESP-IDF may break either.
- The heap of the module falls to 12.5 KB at the lowest, at a megabyte a
  second ([The memory](#the-memory)): what the module does next takes its RAM
  from the places of the relay, 1.5 KB each.
- At a megabyte a second, when the Wi-Fi slows down, the bulk blocks hold every
  buffer of its driver, and it refuses datagrams of the layers, about one a
  second at the most on the bench. The link layer sends a `DATA` again, so a log
  or a configuration comes later; an announcement or a beacon is lost, and the
  next one comes. A command that cannot wait needs a buffer of its own.
- `MemoryLink` is a test double, and not thread-safe: its ends are joined,
  framed and started before the threads of `datalink` run, and only
  `setDown()` and `dropNext()` are called while they run, and `stop()`
  during the last turn of an object, which is an atomic store, as its header
  allows.

## Debt

- Some drops are not counted: a message of an id no watch takes, or of
  the id 0; a message refused by a second sender of a type; a message too
  large for the reliable delivery. They get a counter, and a channel in the
  groups of [telemetry](telemetry.md#the-counters-of-datalink), when one is
  needed.
- The discovery and the announcements do not hold the 50 drones of
  [QG-4](../../specs/context.md#quality-goals): every node greets every
  other node it hears, and announces itself to each neighbour up, so 50
  drones would send about 20 000 frames a second on one Wi-Fi channel, and
  relay about 400 announcements a second onto each UART. A filter of who
  greets whom is not the way out, by the owner's choice: a rework of the
  routing, and of how the nodes are made known, on a graph, will hold them.
  It comes with the test of QG-4 with 50 simulated drones, blocked by a
  launcher of several simulated drones
  ([tests](../../process/tests.md#quality-goals)).
- The ignored node of a full table is counted at each of its
  announcements, about four a second, relayed ones included, though its
  log is written once. TBD: whether the count, too, is once per node;
  blocked by the owner's choice.
