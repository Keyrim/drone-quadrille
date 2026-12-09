# Design: the discovery over UDP, the Wi-Fi of the module, the whole link <!-- omit from toc -->

Read by: whoever plans or builds the UDP link of the Wi-Fi module, the
discovery of the neighbours, the `wifi` component and the speed tests
between the boards and the ground, and the owner who approves it.
Changed: while this step is designed, after the owner's approval. A work
document: the lasting design goes to the docs of
[Docs to update](#docs-to-update).

## Table of contents <!-- omit from toc -->

- [Intent](#intent)
- [Goals, non-goals, anti-goals](#goals-non-goals-anti-goals)
- [Constraints](#constraints)
- [Approaches](#approaches)
- [What changes, in short](#what-changes-in-short)
- [The discovery of the neighbours](#the-discovery-of-the-neighbours)
- [The UDP links](#the-udp-links)
- [The wifi component](#the-wifi-component)
- [The configuration](#the-configuration)
- [The devcontainer on the network of the host](#the-devcontainer-on-the-network-of-the-host)
- [The programs of the laptop](#the-programs-of-the-laptop)
- [The speed tests of the whole link](#the-speed-tests-of-the-whole-link)
- [Running the tests](#running-the-tests)
- [Risks](#risks)
- [Tests](#tests)
- [Docs to update](#docs-to-update)
- [Left to the builder](#left-to-the-builder)
- [Calls made without the owner](#calls-made-without-the-owner)

## Intent

The UART link between the flight controller board and the Wi-Fi module
is built and measured on `feat/datalink-uart`
([UART links](2026-12-09-datalink-uart-links-design.md)). The other hop,
the `gateway` to the ground over the Wi-Fi network, does not exist: the
Wi-Fi module never joins a network, and the UDP link of the module is TBD
([Variants](../../architecture/components/datalink.md#variants)), as how
the `gateway` finds the `backend`
([Links](../../architecture/components/datalink.md#links)).

The owner wants to **validate the whole link**: the Wi-Fi module to the
ground, then the flight controller board to the ground through the
module. The throughput is not the stake; the speed test is the means,
as it was for the UART: every record arrives once, with no loss and no
duplicate, on each path and each way, and the throughput is printed.

On the way, the owner sets two things:

- **The Wi-Fi is a component of its own**, `wifi`: a small manager that
  sets up the Wi-Fi of the chip well, tries to join the network in a
  loop, logs, and tells the state of the connection, behind an interface
  of its own. Implemented for the Wi-Fi module only, for now.
- **Every node finds the others over UDP the same way**, a drone or the
  ground, on the Wi-Fi network or on one PC. Today the simulated
  `flight-controller` sends to `127.0.0.1` and the port of the `backend`,
  and the `backend` only answers
  ([main.cpp](../../../cpp/app/flight-controller/sim/main.cpp)): that
  stops. The neighbours are discovered, and their restarts handled, as
  cleanly as on the UART.

## Goals, non-goals, anti-goals

Goals:

- The discovery of the neighbours by the link layer, the same on every
  link and every node: a beacon broadcast at a period, answered by the
  handshake that exists.
- The UDP link of the laptop reworked for it, and a UDP link of the Wi-Fi
  module, `EspUdpLink`.
- The component `wifi`: `WifiManager`, its interface, and its driver for
  the Wi-Fi module.
- The SSID and the password of the network in `cpp/config/local.cmake`.
- The devcontainer on the network of the host, where the programs of the
  laptop run.
- The speed test run on three paths: the UART alone, as today; the Wi-Fi
  module to the ground; the flight controller board to the ground through
  the module. Each path one way, the other, both ways at once.

Non-goals:

- The programs of the boards, `flight-controller-board` and `gateway`,
  starting `datalink` or `wifi`: the test programs only. The owner said
  the `gateway` does not start the `WifiManager` yet.
- A send of one frame to several neighbours at once, by broadcast or
  multicast: each neighbour gets its own copy in unicast, as today
  ([Approaches](#approaches) says why).
- A grade of the throughput; the tests in the CI, which has no board and
  no Wi-Fi network.
- `wifi` on the laptop: the laptop is on the network of the host, which
  `wifi` does not manage.
- Holding the 50 drones of
  [QG-4](../../specs/context.md#quality-goals). Every node greets every
  other, and announces itself to each neighbour up: at 50 drones, about
  20 000 frames per second on one Wi-Fi channel, and about 400 announcements
  per second relayed onto each UART. The owner refused a filter of who
  greets whom as a patch: what scales is a later rework of the routing and
  of how the nodes are made known, on a graph. Written as a debt of
  `datalink` ([Docs to update](#docs-to-update)).

Anti-goals, what would make it a failure even if it runs:

- A node that knows the address of another in advance, or a side that
  only answers: the ground and the drones behave the same.
- A code path for the loopback: two processes on one PC discover each
  other as two machines on the Wi-Fi network do.
- A beacon that resets a neighbour up, or a neighbour taken twice because
  it is heard by two addresses.
- The UART link, measured on `feat/datalink-uart`, changed in its timing
  or in what it guarantees. It carries one beacon more every 50 ms, and its
  speed test runs again ([On a UART](#the-discovery-of-the-neighbours)).

## Constraints

- **The contract of a link**
  ([abs_link.hpp](../../../cpp/lib/datalink/include/datalink/services/abs_link.hpp)):
  `onFrame()` gives only whole, intact blocks; `send()` never waits, and a
  block it refuses is as one lost. The listener takes the lock of the
  driver.
- **The handshake** of the link layer: a `HELLO` always means a new start
  of its neighbour, which fails the frames in flight to it and forgets
  its ids ([link layer](../../architecture/components/datalink.md#the-link-layer)).
  A `HELLO` sent at a period to every node would break every link at each
  period: the discovery cannot be a `HELLO` broadcast.
- **The relay** sends nothing back on the link a message came from, and
  assumes a tree
  ([node layer](../../architecture/components/datalink.md#the-node-layer)):
  drones that hear each other over UDP stay a tree, since a node with one
  UDP link relays nothing between its UDP neighbours.
- **The Wi-Fi network is shared**: the drone joins it, and never creates
  its own ([context](../../specs/context.md#constraints)). The module is a
  station, addressed by DHCP.
- **The laptop of the owner** has several interfaces: the Wi-Fi, Docker
  bridges, the loopback, and a VPN, `ppp0`, which holds the default route.
  Measured on it: a datagram to `255.255.255.255` or to a multicast group
  leaves by `ppp0`, not by the Wi-Fi; a membership of a multicast group is
  taken on the interface of the default route, `ppp0`. A datagram to the
  broadcast address of an interface (`192.168.1.255`, `127.255.255.255`)
  reaches every socket bound to its port with `SO_REUSEADDR`, in two
  processes of the same PC.
- **The devcontainer** runs today on a bridge network of Compose
  (`drone-quadrille_devcontainer_default`): a broadcast of the Wi-Fi does
  not enter it, and its own do not leave it.
- **The drivers of the boards** share nothing with each other
  ([Variants](../../architecture/components/datalink.md#variants)): the
  UDP link of the module is its own code, not the one of the laptop.
- **No allocation once started**
  ([CPP-7](../../../rules/coding-rules/cpp.md#cpp-7-no-dynamic-allocation-on-a-board-once-started)):
  the code of the project allocates nothing once started. The Wi-Fi and
  lwIP of ESP-IDF allocate their buffers for each packet, which cannot be
  avoided: `wifi` and `EspUdpLink` say so in their docs.
- **ESP-IDF** is v6.1.1, built by `idf_build_process()`, not `idf.py`
  ([build](../../process/build.md)): no managed component of the registry
  is fetched. Its Wi-Fi needs the components `esp_wifi`, `esp_netif`,
  `esp_event` and `lwip`, not yet in
  [node.cmake](../../../cpp/node/esp32c3/node.cmake). The flash is 4 MB;
  the default partition table gives the program 1 MB, which the Wi-Fi and
  lwIP, at `-Og`, may pass.
- **No `#if` per node**
  ([CPP-10](../../../rules/coding-rules/cpp.md#cpp-10-no-preprocessor-condition-on-a-node-or-a-variant)):
  what differs between the link of a UART and of UDP, or between the
  laptop and the module, is in separate files.
- **ADR-0005 is proposed**, not accepted
  ([ADR-0005](../../decisions/0005-the-protocol-of-datalink.md)): the
  discovery changes it in place.
  [DEC-3](../../../rules/decisions.md#dec-3-an-accepted-adr-is-never-modified)
  applies once it is accepted.

## Approaches

How a node finds its neighbours over UDP:

- **A. A beacon broadcast, handled by the link layer.** Each link layer
  broadcasts a new block, `BEACON`, its version and its start number, at a
  period. A node that hears the beacon of a neighbour not up greets it by
  the `HELLO` that exists; a beacon with another start number tells a
  restart. The link says where a broadcast goes: on UDP the broadcast
  address of each interface, on a UART the one peer. The same code on
  every node and every link. Costs a block kind, so a new version of the
  protocol.
- **B. The ground announces itself, in the transports.** The UDP link of
  the laptop broadcasts a datagram of its own, outside the blocks, and the
  link of the module learns the address of the ground from it. The ground
  and the drones then behave differently, and the link layer must still
  learn a neighbour after it starts: two mechanisms for one result.
- **C. The address of the ground in `local.cmake`.** No change to
  `datalink`, but the address of the laptop changes with DHCP and with the
  network, the drones are not discovered, and the ground still only
  answers. Refused by the owner.
- **D. A multicast group rather than a broadcast.** Every node joins a
  group, and sends its beacon to it. Measured on the laptop of the owner,
  the membership is taken on the interface of the default route, the VPN:
  the laptop would not hear the module. On the Wi-Fi, the access point
  sends a multicast as a broadcast to every station anyway, and some
  access points filter multicast. Refused for the broadcast.
- **E. mDNS.** A managed component of ESP-IDF, which this build does not
  fetch, and a name to resolve before the link layer starts. Dropped.

The owner chose A, with the broadcast. Every frame but the beacon goes in
unicast to one neighbour.

A send to several neighbours in one broadcast was weighed and left out:
on Wi-Fi a broadcast goes at the lowest rate, with no acknowledgement and
no retry by the radio, so it often costs more air time than a copy to
each, and is lost more often; the link layer keeps its ids, its window and
its acknowledgements per neighbour; and the traffic goes mostly from a
drone to the ground, one destination.

## What changes, in short

| Piece                                          | Where                                               | Change                                                                                                                    |
| ---------------------------------------------- | --------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------- |
| `LinkKind::BEACON`                             | `datalink/types/link_kind.hpp`                      | New block: `[kind][version][start]`.                                                                                      |
| `PROTOCOL_VERSION`                             | `datalink/constants/datalink_constants.hpp`         | 1 to 2.                                                                                                                   |
| `AbsLink`                                      | `datalink/services/abs_link.hpp`                    | `fixedNeighbour()` removed; `broadcast()` added ([The discovery](#the-discovery-of-the-neighbours)).                      |
| `LinkLayer`                                    | `datalink/services/link_layer.hpp`                  | Beacons, and the greeting of the neighbours it hears; the `HELLO` to a fixed neighbour removed.                           |
| `LinkTiming`                                   | `datalink/models/link_timing.hpp`                   | `helloPeriod` becomes `beaconPeriod`, the same values: 50 ms on a UART, 250 ms on UDP.                                    |
| `Usart1Link`, `EspUartLink`                    | the targets of the boards                           | `broadcast()` sends to the peer; `fixedNeighbour()` removed.                                                              |
| `UdpLink`                                      | `quadrille-datalink-linux`                          | Two sockets, the port of the discovery shared; no fixed neighbour ([The UDP links](#the-udp-links)).                      |
| `EspUdpLink`                                   | `quadrille-datalink-esp32c3`                        | New: the UDP link of the Wi-Fi module.                                                                                    |
| `MemoryLink`                                   | `cpp/lib/datalink/tests/`                           | `broadcast()` to every end joined.                                                                                        |
| `wifi`                                         | `cpp/lib/wifi/`                                     | New component: `WifiManager`, `AbsWifiDriver`, `EspWifiDriver` ([The wifi component](#the-wifi-component)).               |
| The configuration                              | `cpp/config/default.cmake`                          | `QUADRILLE_WIFI_SSID`, `QUADRILLE_WIFI_PASSWORD`, empty; set in `local.cmake`.                                            |
| The components of ESP-IDF                      | `cpp/node/esp32c3/node.cmake`, `sdkconfig.defaults` | `esp_wifi`, `esp_netif`, `esp_event`, `lwip`; the settings of [The wifi component](#the-wifi-component).                  |
| The devcontainer                               | `.devcontainer/`                                    | On the network of the host.                                                                                               |
| `flight-controller-sim`, `backend`             | `cpp/app/`                                          | Each a `UdpLink` on the port of the discovery; no address known in advance.                                               |
| `LinkSpeedTest`, `speed_test_settings.hpp`     | `cpp/lib/datalink/tests/`                           | The timing given; the path of a run and whether the ground sends ([The speed tests](#the-speed-tests-of-the-whole-link)). |
| The relay of the module                        | `cpp/lib/datalink/tests/esp32c3/`                   | New: a node of two links, which relays and logs its counters.                                                             |
| `esp32c3-board-check`, `stm32f405-board-check` | `cpp/check/`                                        | Run the part of the path of a run that is theirs.                                                                         |
| `ground-speed-check`                           | `cpp/check/linux/`                                  | New: the ground end of the speed test, on the laptop.                                                                     |
| ADR-0005                                       | `docs/decisions/`                                   | Its links: the discovery by beacons, the fixed neighbour removed.                                                         |

## The discovery of the neighbours

**The beacon.** A new block, `BEACON = 8`: `[kind][version][start]`, the
size of a greeting. Each link layer sends it at `start()`, then every
`beaconPeriod`, through `AbsLink::broadcast()`, whether its neighbours are
up or not: a node that appears is found within one period. The protocol
moves to version 2; a node of version 1 counts a beacon as a block of an
unknown kind, and is not greeted.

**Where a broadcast goes** is the link's: `broadcast()` replaces
`fixedNeighbour()`.

- `AbsLink::broadcast(block)`: sends a block to every neighbour the
  transport reaches without knowing it; never waits, as `send()`.
- On a UART, the one peer: the frame on the line.
- Over UDP, the broadcast address of each interface of the node
  ([The UDP links](#the-udp-links)).
- `MemoryLink`: every end joined to this one.

**What a beacon from a neighbour does**, by the rules below, in order:

1. Of another version: the neighbour is incompatible, as a greeting of
   another version makes it today, logged once, and not greeted.
2. With the start number of this node: its own beacon, come back by the
   loopback of the transport; ignored.
3. With the start number of another neighbour of this link, up or
   greeted: the same node, heard by another address (a laptop with two
   interfaces on the network of the module); ignored. One node has one
   place on a link.
4. From a neighbour up with the same start: nothing. A beacon refreshes
   nothing: a neighbour up stays up by what it sends in unicast and by the
   `KEEPALIVE`, which test the path that its frames take, which a
   broadcast does not.
5. From a neighbour up with another start: it restarted. It goes down,
   which fails its frames in flight, then it is greeted.
6. From a neighbour not known, or down: it takes a place, with its start
   number, and is greeted by a `HELLO`. A place greeted that does not come
   up within `neighbourLostAfter` is freed, and its start number with it.
   With no place, the beacon is counted (`neighboursFull`).

**The handshake keeps its blocks**: a `HELLO` is answered by a
`HELLO_ACK`, and each puts its sender up. Two nodes that hear each other's
beacons at once greet each other at once; the second `HELLO` finds the
neighbour up, with no frame in flight yet: harmless.

One rule more, for a node heard by two addresses. A greeting whose start
number is held by another place of the link:

- **That place only greeted**: the place moves to the address of the
  greeting, and the greeting is handled there. The address a node answers
  from is where it is reached, whatever address its beacon came from.
- **That place up**: the greeting is ignored, and counted.

It settles as long as one of the two nodes has one address on the network
of the other. The Wi-Fi module has one. The processes of one machine see
each other at the loopback ([The UDP links](#the-udp-links)).

**A `NACK`** puts its neighbour down, as today, and greets it at once,
whatever the neighbour: what only the fixed neighbour had. The `NACK` of
the other frames of the same window find it down and greet nothing.

**What it gives**, on every link:

| Event                                                                                                       | Seen by                                                                            | Within                                                              |
| ----------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------- | ------------------------------------------------------------------- |
| A node appears                                                                                              | Its beacon.                                                                        | `beaconPeriod`.                                                     |
| A node restarts, same address: a UART                                                                       | Its beacon with another start, or the `NACK` of a frame sent to it.                | `beaconPeriod`, or a frame.                                         |
| A node restarts, another address: over UDP, a new port of the data at each start, and maybe a new IP (DHCP) | The new place discovered at its beacon; the old place lost, as a node gone silent. | `beaconPeriod` for the new place, `neighbourLostAfter` for the old. |
| A node goes silent                                                                                          | `neighbourLostAfter`, as today.                                                    | `neighbourLostAfter`.                                               |

**On a UART**, the beacon replaces the `HELLO` sent every `helloPeriod` to
the fixed neighbour while it is down. Each end beacons; the first beacon
heard is greeted. While up, a beacon of 6 bytes framed goes every 50 ms:
about 0.2 % of the line at 921600 baud. The UART speed test runs again to
check it.

**The drones see each other**, accepted by the owner: on the Wi-Fi
network, each `gateway` greets the other `gateway` and the ground; on the
laptop, each simulated `flight-controller` greets the others and the
`backend`. The relay stays a tree
([Constraints](#constraints)). Each such neighbour takes a place in the
table of the link, sized by its program. It holds a few drones, not the
50 of QG-4 ([Goals, non-goals, anti-goals](#goals-non-goals-anti-goals)).

## The UDP links

Both UDP links, the laptop's and the module's, work the same way:

- **Two sockets.** The socket of the **discovery** is bound to the port of
  the discovery, `QUADRILLE_DATALINK_PORT`, on every address, with
  `SO_REUSEADDR`: every node of a machine binds it, and each receives
  every beacon. The socket of the **data** is bound to a port the system
  picks, with `SO_BROADCAST`: it sends the beacons and every block, and
  receives the blocks sent to this node. A beacon leaves from the port of
  the data, so the address it comes from is the neighbour, to which the
  blocks go. A block in unicast to the port of the discovery would reach
  one socket of the machine only: none is sent there.
- **The neighbour** is the IPv4 address and the port of the data of the
  sender, as `UdpLink::NeighbourOf()` makes it today.
- **On the laptop**, a datagram from an address of the laptop itself is
  given as from `127.0.0.1`, with its port. Otherwise, two processes of one
  machine see each other at the address each answers from, which the routes
  of the machine pick for each, and they may never agree. It names a
  neighbour; it does not change how it is discovered.
- **The receive** waits on both sockets, and gives each datagram to the
  listener with its sender. A datagram longer than a block is dropped and
  counted, as today.
- **A send that fails**, the network not up, is refused and logged once
  per run of failures, as today: the link layer counts it as a loss.

The laptop, `UdpLink`:

- The constructor takes the port of the discovery; it has no fixed
  neighbour any more.
- `broadcast()` sends to the broadcast address of each IPv4 interface up
  that has one, read from the system at each call (`getifaddrs()`), and to
  `127.255.255.255` for the loopback: the Wi-Fi, the Docker bridges and the
  loopback each get it, a VPN that holds the default route or not. It
  answers `OK` when one interface took it.
- It runs in its thread, as today.

The Wi-Fi module, `EspUdpLink`, in `quadrille-datalink-esp32c3`:

- lwIP through its sockets; one interface, so `broadcast()` sends to
  `255.255.255.255`. lwIP sends and receives a broadcast only on a socket
  with `SO_BROADCAST`: both sockets have it.
- It knows nothing of `wifi`: before the module has an address, its sends
  fail, and the link layer counts them as lost; once it has one, its
  beacons go out. A change of address is a new neighbour to the others.
- A static FreeRTOS task receives, made by `start()`, at the priority of
  the receive task of `EspUartLink`, above the task of `datalink`. The
  mailbox of a UDP socket of lwIP holds 6 datagrams by default
  (`CONFIG_LWIP_UDP_RECVMBOX_SIZE`): raised to hold a full window of each
  neighbour and the beacons.
- Its stack is measured as the other tasks, a quarter left free.

## The wifi component

A new component, `wifi`: **the connection of a node to the Wi-Fi
network: joined, kept, and its state told.** As the other components, a
manager in `quadrille-wifi`, the same on every node, over a driver per
node behind an interface; only the driver of the Wi-Fi module is written.

**`WifiManager`**, in `quadrille-wifi`, given the time, the diag, its
driver and its `WifiConfig` (the SSID and the password), which the program
gives it; the manager does not know where they come from.

- `init()`: an empty SSID logs an error and leaves the Wi-Fi off, the
  state `OFF`. Else it starts the driver, and asks it to join.
- **The loop**: when the network is lost, or a join fails, it logs why,
  and asks the driver to join again after `RECONNECT_DELAY`, for ever.
  The same reason failing again is logged once per run of failures, as
  the other components do.
- **The state**: `OFF`, `JOINING`, `CONNECTED`, with, once connected, the
  IPv4 address of the node, and the signal (RSSI) when it was joined.
  `state()` reads it from any task.
- **The listeners**: a component that wants the changes adds an
  `AbsWifiListener`, linked into a list of the manager, as the sinks of
  [diag](../../architecture/components/diag.md) are: nothing is allocated.
  It is called on each change of the state.
- **The logs**, as `wifi`: joining the SSID; connected, the address, the
  channel and the signal; lost, and why; the join failed, and why. The
  password is never logged.

**`AbsWifiDriver`**: start the Wi-Fi of the chip, join a network, and tell
its manager when the node got an address, lost it, or was disconnected,
with the reason the chip gives.

**`EspWifiDriver`**, in `quadrille-wifi-esp32c3`, over ESP-IDF:

- `esp_netif`, the default loop of events, a station with DHCP,
  `esp_wifi_init()`, `esp_wifi_start()`: all at start-up, where ESP-IDF
  allocates its buffers.
- **Power save off**, `WIFI_PS_NONE`: by default the station sleeps
  between the beacons of the access point, which delays a frame to it by
  up to a beacon interval, about 100 ms, the `ackTimeout` of
  `UDP_TIMING`.
- The events of the station (disconnected, with its reason) and of IP (got
  an address, lost it) call the manager, from the task of the default loop
  of events of ESP-IDF; the listeners are called there.
- The NVS of ESP-IDF, which the Wi-Fi uses by default to keep its settings
  and its calibration: either initialised by the driver, or turned off in
  `sdkconfig.defaults` ([Left to the builder](#left-to-the-builder)).
- The components `esp_wifi`, `esp_netif`, `esp_event` and `lwip` are added
  to [node.cmake](../../../cpp/node/esp32c3/node.cmake).

`wifi` is unit tested on the laptop with a fake driver: the loop, the
states, the listeners, the empty SSID. `wifi` has no driver on the laptop
nor on the flight controller board.

## The configuration

Two values in [default.cmake](../../../cpp/config/default.cmake), empty,
set again in `local.cmake`, not committed
([Configuration](../../process/build.md#configuration)):

```cmake
# The Wi-Fi network the Wi-Fi module joins; empty leaves its Wi-Fi off.
set(QUADRILLE_WIFI_SSID "")
set(QUADRILLE_WIFI_PASSWORD "")
```

They reach the programs that start a `WifiManager`, today
`esp32c3-board-check` only, by a header generated in the build directory,
its strings escaped for C, so that any character of a password survives:
a compile definition would break on a quote or a semicolon. The CI builds
with both empty.

The password is in the build directory (the cache of CMake, the header)
and in the image of the module, neither committed. The port of the
discovery is `QUADRILLE_DATALINK_PORT`, 14700, already in `default.cmake`,
given to the programs of the module as to those of the laptop.

## The devcontainer on the network of the host

The programs of the laptop run in the devcontainer. It moves to the
network of the host (`network_mode: host` in
[docker-compose.yml](../../../.devcontainer/docker-compose.yml)): it then
has the interfaces and the routes of the laptop, and the measures of
[Constraints](#constraints) hold in it. `initialize.sh` writes a
`hostname` for the container, which Docker may refuse on the network of
the host: the builder checks it, and drops the line if so. The firewall of
the laptop, if one runs, must let in UDP on the port of the discovery and
on the ports of the data.

The test of the whole link runs on a native Linux host. Under WSL2, the
network of the host is the one of its virtual machine, behind a NAT,
unless its mirrored networking is on: untested, and the setup says so.

## The programs of the laptop

- **`backend`** and **`flight-controller-sim`** each make a `UdpLink` on
  the port of the discovery; the simulated `flight-controller` no longer
  names `127.0.0.1`. The `backend` sizes the table of its link for the
  drones it serves, each simulated `flight-controller` for the others
  and the `backend`.
- The unit tests of the UDP links take a port of the discovery of their
  own, free, never `QUADRILLE_DATALINK_PORT`: two tests in parallel, or a
  test and a `backend` running, must not meet.

## The speed tests of the whole link

`LinkSpeedTest` stays the test
([link_speed_test.hpp](../../../cpp/lib/datalink/tests/link_speed_test.hpp));
what passes and what is printed do not change: every record of its own
acknowledged when it sends, `RECORDS` records taken once when its peer
sends, none taken again; the throughput printed, not graded.

**Its changes**:

- The timing of its link is given, `UART_TIMING` or `UDP_TIMING`, not
  fixed to the UART.
- The baud rate of its options becomes the baud rate of the UART on the
  path, or none: the theoretical throughput and its share are printed only
  when a UART is on the path, the narrowest hop. The Wi-Fi has no rate to
  compare to.
- Its peer is any node of a type, near or behind the relay: it waits for
  the node to appear through the watch of its type, as today.

**The path of a run**, in
[speed_test_settings.hpp](../../../cpp/lib/datalink/tests/speed_test_settings.hpp),
read by the three programs so that they never differ:

| `SPEED_TEST_PATH` | The two ends                     | The Wi-Fi module                                | Theoretical |
| ----------------- | -------------------------------- | ----------------------------------------------- | ----------- |
| `UART`            | Flight controller board, module. | An end, over `EspUartLink`, as today.           | The UART.   |
| `WIFI`            | Module, ground.                  | An end, over `EspUdpLink`.                      | None.       |
| `CHAIN`           | Flight controller board, ground. | The relay, over `EspUartLink` and `EspUdpLink`. | The UART.   |

Whether each end sends: `FLIGHT_CONTROLLER_SENDS`, `GATEWAY_SENDS`, and
`GROUND_SENDS`, new, read for the type `BACKEND`. The ends of the path
that send give the way: one way, the other, both ways at once. A
`static_assert` refuses a path where no end sends. `SPEED_TEST_BAUD`
stays, for the UART of the paths `UART` and `CHAIN`.

**The relay of the module**, path `CHAIN`: a node of type `GATEWAY` with
its two links, `EspUartLink` at `SPEED_TEST_BAUD` timed by `UART_TIMING`,
`EspUdpLink` timed by `UDP_TIMING`. It sends and takes nothing of its own.
It waits for the flight controller board and the ground to appear, then
runs until nothing was relayed for `IDLE_END`, or the bound of a run, and
prints its counters: of each link layer, of the node layer and of each
transport, and the stacks left free. It grades nothing: the ends do.

**The programs**:

- **`esp32c3-board-check`**: the check of `time`, the check of `datalink`
  in memory, then, by the path: `UART`, the speed test as today; `WIFI`,
  the `WifiManager` started, the wait for `CONNECTED` within
  `WIFI_WAIT`, then the speed test over `EspUdpLink` to the ground;
  `CHAIN`, the `WifiManager`, the wait, then the relay. It prints `PASSED`
  or `FAILED`, a Wi-Fi that never connected being a `FAILED`.
- **`stm32f405-board-check`**: `UART`, the speed test to the module as
  today; `CHAIN`, the speed test to the ground; `WIFI`, it logs that it is
  not on the path.
- **`ground-speed-check`**, new, in `cpp/check/linux/`, built by the
  `linux` preset: a node of type `BACKEND` over a `UdpLink` on the port of
  the discovery, timed by `UDP_TIMING`, with a `ThreadDatalinkDriver` and
  its logs on the standard output. `WIFI`, the speed test to the module;
  `CHAIN`, to the flight controller board; `UART`, it says it is not on
  the path. It returns 0 when its test passed. The CI builds it, and does
  not run it.

## Running the tests

1. Set `QUADRILLE_WIFI_SSID` and `QUADRILLE_WIFI_PASSWORD` in
   `cpp/config/local.cmake`; the laptop on the same network, its
   devcontainer on the network of the host.
2. No `backend` nor simulated `flight-controller` running: the ground of
   the test is the only `BACKEND`, and its peer the only node of its type.
3. Set `SPEED_TEST_PATH` and the `SENDS` of the way; build the three
   presets.
4. Flash `esp32c3-board-check` on the module, and, for `CHAIN`,
   `stm32f405-board-check` on the board, wired as on the UART
   ([UART links](2026-12-09-datalink-uart-links-design.md#constraints)).
5. Start `ground-speed-check` in the devcontainer, `scripts/logs.sh
   esp32c3` and, for `CHAIN`, `scripts/logs.sh stm32f405`; reset the
   module.
6. Read the reports: `WIFI`, then `CHAIN`, each one way, the other, both
   ways; `CHAIN` at the baud rate the UART held.

## Risks

- **The access point** may isolate its stations from each other, or drop
  broadcasts: the module and the laptop never meet. The laptop sees no
  beacon of the module, and the module none of the laptop.
- **The priorities on the module**: the task of lwIP (`tcpip`) runs by
  default at 18 of 25, below the receive tasks of the links and the task
  of `datalink`, around 20 and 21. A busy `datalink` could delay lwIP,
  and the frames with it. To measure; `CONFIG_LWIP_TCPIP_TASK_PRIO` may
  move it.
- **The size of the image** of the module with the Wi-Fi and lwIP, at
  `-Og`, may pass the 1 MB of the default partition table: then the table
  for a large single program (`CONFIG_PARTITION_TABLE_SINGLE_APP_LARGE`).
- **The timing of UDP** on the Wi-Fi: `ackTimeout` 100 ms; a radio that
  retries, or an access point slow to forward, sends frames again for
  nothing, which the `duplicates` of the link layer show.
- **The broadcast of the laptop** goes to every interface it has, Docker
  bridges and VPN included: a few bytes every 250 ms each.
- **The drones that see each other** take places in the tables of their
  links; a table too small leaves out the ground, counted in
  `neighboursFull`.
- **A start number drawn twice** on one link, 1 in 2³² per pair: the
  second node is taken for the first heard by another address, and
  ignored until the first is lost.
- **The UART** carries the beacons while up, and loses the `HELLO` of the
  fixed neighbour: its speed test runs again.

## Tests

- **Unit, on the laptop**: the beacon and the rules of
  [The discovery](#the-discovery-of-the-neighbours), each, over
  `MemoryLink`: a node appears, restarts, by the same address or another,
  is heard by two addresses, hears itself, is of another version, the
  table full, a place greeted that never answers, a greeting from a second
  address while its place is greeted or up. The handshake and the
  `NACK` that greets. Over two `UdpLink` of the laptop on a port of their
  own: two nodes discover each other, and one that restarts is seen.
  `WifiManager` with a fake driver. The speed test over `MemoryLink` with
  `UDP_TIMING`, and through a relay of two links, as
  `test_board_scenario.cpp` does.
- **On the laptop**: a `backend` and two simulated `flight-controller`
  discover each other in the devcontainer.
- **On the boards**: the UART speed test again, path `UART`; then `WIFI`
  and `CHAIN`, each way.
- Before handing back: every preset built, the unit tests and every lint
  script run, as [setup](../../process/setup.md) says.

## Docs to update

- [ADR-0005](../../decisions/0005-the-protocol-of-datalink.md), still
  proposed: its links find each other by beacons, the fixed neighbour
  removed, and the options of [Approaches](#approaches) among its options.
- [datalink](../../architecture/components/datalink.md): the beacon and its
  rules in [The link layer](../../architecture/components/datalink.md#the-link-layer)
  and [The blocks of the link layer](../../architecture/components/datalink.md#the-blocks-of-the-link-layer);
  the fixed neighbour removed; `EspUdpLink` in
  [Variants](../../architecture/components/datalink.md#variants), its TBD
  removed; the row `gateway` - `backend` of
  [Links](../../architecture/components/datalink.md#links), its TBD
  removed; the UDP in
  [The transports](../../architecture/components/datalink.md#the-transports);
  the speed test on three paths; CPP-7 for `EspUdpLink` in
  [Rules not followed](../../architecture/components/datalink.md#rules-not-followed);
  in [Debt](../../architecture/components/datalink.md#debt), the
  discovery and the announcements that do not hold 50 drones, and the
  rework of the routing that will.
- **`wifi`**: a doc of its own, `docs/architecture/components/wifi.md`, as
  the other components; CPP-7 in its rules not followed; and `wifi` in
  [logical-components](../../architecture/logical-components.md), with its
  responsibility, and its arrow to the Wi-Fi network.
- [build](../../process/build.md): the two values of the configuration,
  the components of ESP-IDF, `ground-speed-check` in the targets.
- [setup](../../process/setup.md) and the
  [devcontainer](../../../.devcontainer/README.md): the network of the
  host, and why.
- [tests](../../process/tests.md): the tests of the whole link, and their
  manual tests.
- [hardware](../../hardware/hardware.md): the Wi-Fi module a station of
  the network, its power save off.
- [glossary](../../specs/glossary.md): beacon.

## Left to the builder

- The names of the files, of the constants and of the values of
  `WifiState`, as proposed here or better.
- `RECONNECT_DELAY`, `WIFI_WAIT`, and the period of the logs of a join
  that keeps failing.
- The NVS of ESP-IDF: initialised by the driver, or the Wi-Fi told not to
  use it; the threshold of the authentication (WPA2 at the least, or open
  when the password is empty); the name of the module given to DHCP.
- The size of the mailbox of a UDP socket of lwIP, and of the buffers of
  the Wi-Fi; the priority and the stack of the receive task of
  `EspUdpLink`; the priority of the task of lwIP, if measured too low.
- The partition table, if the image passes 1 MB.
- How the laptop lists its interfaces, and how often.
- How the header of the Wi-Fi values is generated.
- Whether `hostname` stays in `initialize.sh`.

## Calls made without the owner

- The block `BEACON`, its layout, and the protocol at version 2;
  `fixedNeighbour()` replaced by `broadcast()` on every link, the UART
  included, so that one mechanism remains.
- The rules on a beacon: a node told apart by its start number on a link;
  a beacon that refreshes nothing; a place greeted freed after
  `neighbourLostAfter`; the `NACK` that greets any neighbour.
- A greeting from a second address of a node moves its place while the
  place is only greeted, and is ignored once it is up.
- On the laptop, a datagram from an address of the laptop named as from
  `127.0.0.1`: it names a neighbour, the discovery stays the same.
- The UART beacons while up too, one mechanism on every link, at 0.2 % of
  the line.
- The test of the whole link on a native Linux host; WSL2 untested.
- `helloPeriod` renamed `beaconPeriod`, with the same values.
- Two sockets per UDP link, the port of the discovery shared, the port of
  the data picked by the system; `QUADRILLE_DATALINK_PORT` as the port of
  the discovery.
- The broadcast address of each interface on the laptop, and
  `127.255.255.255`; `255.255.255.255` on the module.
- `EspUdpLink` that knows nothing of `wifi`.
- `wifi` as a logical component in
  [logical-components](../../architecture/logical-components.md), its
  responsibility, its manager over a driver, its states, its listeners
  linked into a list, its logs.
- Power save off on the module.
- The Wi-Fi values through a generated header, not a compile definition.
- The path of a run in the settings header, `GROUND_SENDS`, and the relay
  that grades nothing.
- `ground-speed-check`, its name, its place in `cpp/check/linux/`.
- The test programs of the boards wait for the Wi-Fi, a Wi-Fi that never
  connects failing the program of the module.
- ADR-0005 changed in place, as it is only proposed.
