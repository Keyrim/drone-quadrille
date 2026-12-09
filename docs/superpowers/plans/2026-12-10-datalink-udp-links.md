# The discovery over UDP, the Wi-Fi, the whole link: implementation plan <!-- omit from toc -->

Read by: whoever builds the discovery of the neighbours, the UDP links,
the `wifi` component and the speed tests of the whole link, task by task.
Changed: while this step is built, after the owner's approval. A work
document: the lasting design goes to the docs the tasks update.

> **For agentic workers:** REQUIRED SUB-SKILL: Use
> superpowers:subagent-driven-development (recommended) or
> superpowers:executing-plans to implement this plan task-by-task. Steps
> use checkbox (`- [ ]`) syntax for tracking.

**Goal:** every node finds its neighbours by a beacon, the same way on a
UART and over UDP; the Wi-Fi module joins the Wi-Fi network through a
`wifi` component and talks UDP; and the speed test shows that every
record arrives once from the module to the ground, and from the flight
controller board to the ground through the module.

**Architecture:** the link layer broadcasts a `BEACON` through
`AbsLink::broadcast()` and greets the neighbours it hears, in place of the
fixed neighbour. `UdpLink` (laptop) and `EspUdpLink` (module) each have a
socket of the discovery on a shared port and a socket of the data on a
port the system picks. `wifi` is a manager over a driver, `EspWifiDriver`
on the module. `LinkSpeedTest` takes its timing, runs on three paths set
in one header, with a relay node on the module for the chain, and a ground
program on the laptop.

**Tech Stack:** C++20, CMake presets `linux`, `stm32f405`, `esp32c3`;
FreeRTOS; ESP-IDF v6.1.1 (Wi-Fi, esp_netif, lwIP); POSIX sockets on the
laptop; nanopb; GoogleTest.

**Spec:**
[2026-12-10-datalink-udp-links-design.md](../specs/2026-12-10-datalink-udp-links-design.md):
read it with this plan.

## Table of contents <!-- omit from toc -->

- [Global Constraints](#global-constraints)
- [Commands](#commands)
- [Review Focus](#review-focus)
- [Task 1: The beacon in the link layer](#task-1-the-beacon-in-the-link-layer)
- [Task 2: The UDP link of the laptop](#task-2-the-udp-link-of-the-laptop)
- [Task 3: The devcontainer on the network of the host](#task-3-the-devcontainer-on-the-network-of-the-host)
- [Task 4: The wifi component](#task-4-the-wifi-component)
- [Task 5: The Wi-Fi of the module](#task-5-the-wi-fi-of-the-module)
- [Task 6: `EspUdpLink`](#task-6-espudplink)
- [Task 7: The speed test on three paths](#task-7-the-speed-test-on-three-paths)
- [Task 8: The test programs](#task-8-the-test-programs)
- [Task 9: The runs](#task-9-the-runs)

## Global Constraints

- Everything written is in English: code, comments, docs, commits
  ([R-1](../../../rules/global.md#r-1-english-everywhere)).
- The rules of [cpp.md](../../../rules/coding-rules/cpp.md) hold, among
  them: no exception, no RTTI on a board, no allocation by the code of the
  project on a board once started (CPP-7), a driver lives in a component
  and the node folder only boots (CPP-9), no `#if` per node (CPP-10),
  Doxygen on every declaration of a header (CPP-11), one class per file
  (CPP-17), a failure returned as an enum starting at `OK` (CPP-15).
- Commits follow Conventional Commits (CONTRIB-1), end with
  `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`, and go on the
  branch `feat/datalink-udp`, in the worktree
  `/home/tmagne/project/drone-quadrille/.claude/worktrees/datalink-udp`.
  Each commit adds its own files by name. Nothing outside the worktree is
  changed: the main checkout and its devcontainer belong to other work.
- `cpp/config/local.cmake` of the worktree, not committed, holds the SSID
  and the password of the bench network. Never print, log, copy or commit
  the password.
- The beacon: `LinkKind::BEACON = 8`, `[kind][version][start]`, 6 bytes,
  the start big-endian as in a greeting. `PROTOCOL_VERSION` = 2.
- `LinkTiming::beaconPeriod` replaces `helloPeriod`: 50 ms in
  `UART_TIMING`, 250 ms in `UDP_TIMING`; the other values unchanged.
- The port of the discovery is `QUADRILLE_DATALINK_PORT`, 14700. A block in
  unicast is never sent to it.
- The laptop broadcasts to the broadcast address of each IPv4 interface up
  with `IFF_BROADCAST`, and to `127.255.255.255`; the module to
  `255.255.255.255`.
- On the laptop, a datagram from an IPv4 address of the laptop is named
  `UdpLink::NeighbourOf(INADDR_LOOPBACK, port)`.
- The Wi-Fi of the module: a station, DHCP, `WIFI_PS_NONE`; the values
  `QUADRILLE_WIFI_SSID` and `QUADRILLE_WIFI_PASSWORD`, empty in
  `default.cmake`; the password never logged.
- Priorities on the module: the clocks `configMAX_PRIORITIES - 3`, the
  receive tasks of `EspUartLink` and `EspUdpLink` `- 4`, the task of
  `datalink` `- 5`.
- The speed test: `SPEED_TEST_PATH` one of `UART`, `WIFI`, `CHAIN`,
  committed as `UART`; `FLIGHT_CONTROLLER_SENDS`, `GATEWAY_SENDS`,
  `GROUND_SENDS`, committed `true`; `SPEED_TEST_BAUD` 921600.
- The report uses integers only, as in the UART step.
- Each doc a task changes follows
  [markdown.md](../../../rules/coding-rules/markdown.md) and
  [documentation.md](../../../rules/documentation.md).

## Commands

Every build, test and flash runs in the container `quadrille-udp-dev`,
made from the image of the devcontainer, on the network of the host, with
`/dev` and the repository mounted at the same paths as on the host. It is
reached from the host by:

```sh
WT=/home/tmagne/project/drone-quadrille/.claude/worktrees/datalink-udp
DX="docker exec -u dev -w $WT quadrille-udp-dev bash -lc"
```

Git runs on the host, in the worktree.

| What                   | Command                                                                                            |
| ---------------------- | -------------------------------------------------------------------------------------------------- |
| Build a preset         | `$DX 'scripts/build.sh linux'` (or `stm32f405`, `esp32c3`)                                         |
| Build the module check | `$DX 'scripts/build.sh esp32c3 esp32c3-board-check'`                                               |
| Unit tests, some       | `$DX 'cd cpp && ctest --preset linux -R <regex> --output-on-failure'`                              |
| Unit tests, all        | `$DX 'cd cpp && ctest --preset linux --output-on-failure -j8'`                                     |
| Lint                   | `$DX 'scripts/lint-cpp.sh'`, `$DX 'scripts/lint-markdown.sh'`, `$DX 'scripts/lint-message-ids.sh'` |
| Flash                  | `$DX 'scripts/flash.sh <preset> <target>'`                                                         |

The tasks run on two tracks, each in its own worktree, and meet before
Task 6:

| Track    | Folder under `.claude/worktrees/` | Branch                   | Tasks   |
| -------- | --------------------------------- | ------------------------ | ------- |
| datalink | `datalink-udp`                    | `feat/datalink-udp`      | 1, 2, 7 |
| wifi     | `datalink-udp-wifi`               | `feat/datalink-udp-wifi` | 4, 5, 3 |

Once both are done, `feat/datalink-udp-wifi` is merged into
`feat/datalink-udp`, and Tasks 6, 8 and 9 run there. The wifi track runs
the same commands, with `WT` on its own worktree.

A task is done when its tests pass, every preset it touches builds with
no warning, and `lint-cpp.sh` and `lint-markdown.sh` pass. The unit tests
run with `-j8` at least once per task that touches UDP: tests in parallel
must not meet.

## Review Focus

- Two processes of one machine, heard through the loopback and through
  each interface, see each other once, at `127.0.0.1`: Task 2,
  `UdpLink.APeerOnThisMachineIsNamedByTheLoopback`.
- Two nodes that beacon at the same instant end up once each, with no
  frame failed: Task 1, `LinkLayer.CrossedGreetingsBringBothUpOnce`.
- A UDP node restarts on a new port while the table of its peer has one
  place: the new address gets it once the old is lost, not before: Task 1,
  `LinkLayer.ARestartOnANewAddressTakesThePlaceOnceTheOldIsLost`.
- A join that keeps failing for the same reason fills no log: one line per
  run of the same reason, and a line again once the reason changes or a
  join succeeds: Task 4, `WifiManager.TheSameFailureIsLoggedOncePerRun`.
- A password with a quote, a backslash, a semicolon and spaces reaches the
  program intact: Task 5, `WifiValues.AnyCharacterSurvives`.

---

## Task 1: The beacon in the link layer

**Files:**

- Modify: `cpp/lib/datalink/include/datalink/types/link_kind.hpp`,
  `types/neighbour_state.hpp`, `models/link_timing.hpp`,
  `models/link_layer_counters.hpp`, `constants/datalink_constants.hpp`,
  `constants/link_timings.hpp`, `services/abs_link.hpp`,
  `services/link_layer.hpp`, `services/datalink_manager.hpp`
- Modify: `cpp/lib/datalink/src/services/link_layer.cpp`,
  `src/services/datalink_manager.cpp`
- Modify: `UdpLink`, `Usart1Link`, `EspUartLink` (`include/` and `src/`):
  `fixedNeighbour()` out, `broadcast()` in
- Modify: `cpp/lib/datalink/tests/memory_link.hpp`, and every test, fixture
  and check that makes a `MemoryLink` or names `fixedNeighbour`
  (`grep -rn "fixedNeighbour\|MemoryLink" cpp/`), `cpp/lib/diag/tests/test_ground_log.cpp`
- Test: `cpp/lib/datalink/tests/test_link_layer.cpp`
- Docs: `docs/architecture/components/datalink.md` (The link layer, The
  blocks of the link layer, The values),
  `docs/decisions/0005-the-protocol-of-datalink.md`,
  `docs/specs/glossary.md` (beacon)

**Interfaces:**

- Produces:
  - `virtual AbsLink::SendResult AbsLink::broadcast(std::span<const std::uint8_t> block) = 0;`
    sends to every neighbour the transport reaches without knowing it,
    never waits. `fixedNeighbour()` removed from `AbsLink` and every link.
  - `LinkKind::BEACON = 8`; `NeighbourState::GREETED`: heard by its beacon,
    sent a `HELLO`, no answer yet.
  - `LinkLayerCounters::secondAddress`: beacons and greetings ignored, their
    start number held by another place of the link.
  - `LinkTiming::beaconPeriod`.
  - `MemoryLink(Neighbour self)`; `MemoryLink::broadcast()` gives the block
    to every end joined, as `send()` would to each.
  - `UdpLink` keeps its constructor until Task 2; its `broadcast()` sends to
    the neighbour it was given, if any, so that `backend` and
    `flight-controller-sim` keep meeting until then.
  - `Usart1Link::broadcast()` and `EspUartLink::broadcast()`:
    `send(NEIGHBOUR, block)`.

- [ ] **Step 1: Write the failing tests** in `test_link_layer.cpp`, over
  `LinkLayerPair` with neither side fixed. Replace the tests of the fixed
  neighbour: `TheSideWithNoFixedNeighbourSendsNoHello`,
  `AHelloIsSentAgainEveryHelloPeriodWhileDown`,
  `NacksWhileDownSendNoHelloBeforeHelloPeriod`,
  `AFastRestartOfTheSideWithNoFixedNeighbourRecovers`,
  `ARestartedNeighbourWithNoFixedNeighbourHasItsNewIdsDelivered` become the
  tests below, with the same intent where one remains. New tests:

  ```cpp
  TEST(LinkLayer, EachSideBeaconsAtStartThenEveryBeaconPeriod)
  // sentOf(BEACON) on each link: 1 after start(), 2 after process() at
  // start + beaconPeriod, whether the other side is up or not.
  TEST(LinkLayer, ABeaconFromANodeNotKnownIsGreeted)
  // B hears A's beacon: B sends one HELLO, A answers; both up.
  TEST(LinkLayer, CrossedGreetingsBringBothUpOnce)
  // both beacon at t0, both greet: each up once (onNeighbourUp count 1),
  // failedAfterRetries 0 on both.
  TEST(LinkLayer, ABeaconFromANeighbourUpWithTheSameStartChangesNothing)
  // no HELLO sent, lastHeard not refreshed: the neighbour still goes down
  // at neighbourLostAfter when only beacons come.
  TEST(LinkLayer, ABeaconWithAnotherStartFromANeighbourUpIsARestart)
  // a DATA in flight fails (failedAfterRetries 1), down then up again.
  TEST(LinkLayer, ItsOwnBeaconIsIgnored)
  // inject a beacon with the own start from another address: no HELLO.
  TEST(LinkLayer, ANodeHeardByASecondAddressIsIgnoredOnceUp)
  // B up at A_ADDRESS; a beacon then a HELLO with A's start from 0x0C:
  // no HELLO_ACK to 0x0C, secondAddress 2, one neighbour up.
  TEST(LinkLayer, AGreetingFromASecondAddressMovesAPlaceOnlyGreeted)
  // B greeted A at 0x0C (beacon injected from 0x0C); A's HELLO_ACK comes
  // from A_ADDRESS: A up at A_ADDRESS, nothing at 0x0C.
  TEST(LinkLayer, APlaceGreetedThatNeverAnswersIsFreed)
  // beacon from 0x0C, no answer: after neighbourLostAfter the place is
  // free, a table of 1 takes the next node.
  TEST(LinkLayer, ABeaconOfAnotherVersionLeavesTheNeighbourIncompatible)
  // no HELLO, incompatible 1, onIncompatible once for two beacons.
  TEST(LinkLayer, ARestartOnANewAddressTakesThePlaceOnceTheOldIsLost)
  // table of 1, A up at A_ADDRESS; beacons of a new start from 0x0C:
  // neighboursFull counts them, until A_ADDRESS is lost; then 0x0C up.
  TEST(LinkLayer, ANackGreetsTheNeighbourAtOnce)
  // in place of ANackPutsTheNeighbourDownAndAHelloGoesOutAtOnce: for any
  // neighbour, one HELLO for a window of NACKs.
  ```

  `ProcessReturnsTheNextTimeSomethingIsDue` adds: with nothing up, the next
  beacon is due at `start + beaconPeriod`, not `now + IDLE_WAIT`.

- [ ] **Step 2: Run them to check they fail.**
  Run `ctest --preset linux -R LinkLayer`. Expected: build failure on
  `BEACON`, `broadcast`, `GREETED`, `secondAddress`.

- [ ] **Step 3: Implement** the interfaces above, and in `LinkLayer`:
  - `start()` broadcasts a beacon; `process()` broadcasts one each
    `beaconPeriod` and returns its time among the deadlines; it frees a
    `GREETED` place once `now - lastSent >= neighbourLostAfter`, with no
    call to the listener.
  - `onBlock()` takes `BEACON` (size `GREETING_SIZE`, else `malformed`) to a
    new `onBeacon()`, which applies the rules 1 to 6 of
    [The discovery](../specs/2026-12-10-datalink-udp-links-design.md#the-discovery-of-the-neighbours)
    in their order; from a `GREETED` place, the same start does nothing,
    another start greets again.
  - `onGreeting()`, before `find()`/`place()`: when no place has `from`,
    and another place `UP` or `GREETED` has the start of the greeting: `UP`,
    count `secondAddress` and return; `GREETED`, set its address to `from`
    and go on with it.
  - `onNack()` greets any neighbour it puts down; `goDown()` no longer
    schedules a `HELLO`; `m_fixedNeighbour`, `m_nextHello` and `sendHello()`
    go, `m_nextBeacon` comes.
  - `PROTOCOL_VERSION` 2; `IDLE_WAIT` stays, as the bound when nothing else
    is due.
  - `DatalinkManager::LinkPort::broadcast()` releases the lock of the
    driver, as `send()` does.

- [ ] **Step 4: Migrate the callers.** `MemoryLink(self, fixed)` becomes
  `MemoryLink(self)` everywhere; a test that relied on "the side with no
  fixed neighbour only answers" now expects both sides to beacon; the
  board scenario and the speed test over `MemoryLink` keep their results.

- [ ] **Step 5: Run the tests.** `ctest --preset linux --output-on-failure
  -j8`: all pass. Build `stm32f405` and `esp32c3`: no warning.

- [ ] **Step 6: Update the docs.** In `datalink.md`, the link layer says
  what a beacon does and why a beacon refreshes nothing; `BEACON` in the
  table of the blocks; `beaconPeriod` in The values; every "fixed
  neighbour" gone. ADR-0005, still proposed: its links find each other by
  beacons, and the options of the spec's Approaches among its options.
  Glossary: beacon. Run `lint-markdown.sh`.

- [ ] **Step 7: Commit** `feat(datalink): find the neighbours by a beacon
  on every link`.

## Task 2: The UDP link of the laptop

**Files:**

- Modify: `cpp/lib/datalink/include/datalink/linux/udp_link.hpp`,
  `src/linux/udp_link.cpp`
- Create: `cpp/lib/datalink/tests/free_udp_port.hpp`
- Modify: `cpp/app/backend/main.cpp`, `cpp/app/flight-controller/sim/main.cpp`
  and their `CMakeLists.txt`
- Create: `cpp/check/linux/CMakeLists.txt`, `discovery_check.cpp`;
  modify `cpp/CMakeLists.txt` (`check/linux` on the `linux` preset)
- Test: `cpp/lib/datalink/tests/test_udp_link.cpp`,
  `tests/test_datalink_over_udp.cpp`, `cpp/lib/diag/tests/test_ground_log.cpp`
- Docs: `datalink.md` (Variants, Links, The transports), `build.md`
  (`discovery-check` in the targets), `tests.md` (its manual test)

**Interfaces:**

- Consumes: `AbsLink::broadcast()` (Task 1).
- Produces:
  - `UdpLink(diag::DiagManager &diag, std::uint16_t discoveryPort)`.
  - `std::uint16_t UdpLink::dataPort() const`, in place of `localPort()`:
    0 until started.
  - `static Neighbour UdpLink::NeighbourOf(std::uint32_t ipv4, std::uint16_t port)`,
    unchanged.
  - `std::uint16_t freeUdpPort()`, in `free_udp_port.hpp`: a port no socket
    of the machine holds now (bind to 0, read it, close).
  - Program `discovery-check`, in `cpp/check/linux/`:
    `discovery-check <backend|flight-controller|gateway> <expected> <seconds>`.
    One node of that type over `UdpLink{diag, QUADRILLE_DATALINK_PORT}`,
    `UDP_TIMING`, a table of 16 neighbours and 16 nodes; it watches every
    type, logs each node appeared or lost with its type and identity, and
    after `<seconds>` prints the nodes up; exit 0 when exactly `<expected>`
    other nodes are up.

- [ ] **Step 1: Write the failing tests**, each on a discovery port of
  `freeUdpPort()`:

  ```cpp
  TEST(UdpLink, TwoLinksOnOneDiscoveryPortBothReceiveABroadcast)
  // A, B, C on one port: A.broadcast(block); B and C each get it once per
  // interface at most, from NeighbourOf(INADDR_LOOPBACK, A.dataPort()).
  TEST(UdpLink, ABlockGoesToTheDataPortOfItsNeighbourOnly)
  // A.send(neighbour of B, block): B gets it, C does not.
  TEST(UdpLink, APeerOnThisMachineIsNamedByTheLoopback)
  // every block B gets from A, broadcast or not, names 127.0.0.1 and
  // A.dataPort(), never another IP.
  TEST(UdpLink, ADatagramLongerThanABlockIsDroppedAndCounted)
  TEST(UdpLink, ASendAfterStopFails)
  TEST(DatalinkOverUdp, TwoNodesDiscoverEachOther)
  // two managers, UDP_TIMING, no address given: each watch of the type of
  // the other tells it appeared within 1 s.
  TEST(DatalinkOverUdp, ARestartedNodeIsFoundAgainOnItsNewPort)
  // one manager stopped and made again: it appears again within
  // beaconPeriod + LOST_AFTER, its messages delivered.
  TEST(DatalinkOverUdp, FiveNodesAllSeeEachOther)
  // five managers, one BACKEND and four FLIGHT_CONTROLLER, each a table of
  // 8 neighbours: within 2 s, each has the four others appeared, and the
  // backend gets a message from each drone.
  ```

  The tests of the old constructor that `test_udp_link.cpp` holds go or
  move to these.

- [ ] **Step 2: Run them to check they fail.** `ctest --preset linux -R
  "UdpLink|DatalinkOverUdp"`: build failure on the constructor.

- [ ] **Step 3: Implement** `UdpLink`:
  - The socket of the discovery: `SO_REUSEADDR`, bound to `INADDR_ANY` and
    the discovery port; it only receives.
  - The socket of the data: `SO_BROADCAST`, bound to `INADDR_ANY` and port
    0; it sends every block and every broadcast, and receives.
  - The thread waits on both with `poll()`, with a timeout so that `stop()`
    ends it.
  - `broadcast()` reads `getifaddrs()` at each call: each `AF_INET`
    interface up with `IFF_BROADCAST` gets the block at its `ifa_broadaddr`,
    and `127.255.255.255` gets it too, on the discovery port. `OK` when one
    send succeeded.
  - A datagram from an address of the machine is named by the loopback.
    Keep the addresses of the machine as `broadcast()` reads them, and
    read them again when a datagram comes from an address that is not in
    them, at most once per second.
  - The failures of `send()` and of `broadcast()` are logged once per run,
    as today.

- [ ] **Step 4: Move the programs.** `backend` and `flight-controller-sim`
  make `UdpLink{diag, QUADRILLE_DATALINK_PORT}`; the sim no longer names
  `INADDR_LOOPBACK`. The `backend` keeps a place per drone it serves in the
  table of its link; each sim a place for the `backend` and for each other
  sim it may hear. `test_ground_log.cpp` follows the new constructor.
  Write `discovery-check`, then run five of it in `quadrille-udp-dev`, one
  `backend` and four `flight-controller`, each expecting 4, for 10 s: all
  five exit 0.

- [ ] **Step 5: Run the tests** with `-j8`, twice: all pass, none meets
  another.

- [ ] **Step 6: Update the docs.** `datalink.md`: `UdpLink` in Variants
  (two sockets, the loopback name); the row `flight-controller` `sim` -
  `backend` of Links (the neighbour found by its beacon, no port known in
  advance); Over UDP in The transports.

- [ ] **Step 7: Commit** `feat(datalink): discover the neighbours over UDP
  on the laptop`.

## Task 3: The devcontainer on the network of the host

**Files:**

- Modify: `.devcontainer/docker-compose.yml`, `.devcontainer/initialize.sh`
- Docs: `.devcontainer/README.md`, `docs/process/setup.md`

- [ ] **Step 1:** Add `network_mode: host` to the service `devcontainer`.
- [ ] **Step 2:** Check that Compose accepts it with the `hostname` that
  `initialize.sh` writes, without starting nor recreating any container:
  `docker compose -p quadrille-check -f .devcontainer/docker-compose.yml -f <a
  host.yml written as initialize.sh writes it> config`, then
  `docker run --rm --network host --hostname x <image> true` for the pair
  itself. If Docker refuses the pair, `initialize.sh` writes no
  `hostname`. The container `quadrille-udp-dev` of the Commands already
  runs on the network of the host for this plan.
- [ ] **Step 3:** Docs: the README of the devcontainer and `setup.md` say
  it runs on the network of the host, why (the beacons of the module must
  reach the programs of the laptop), that a firewall must let in UDP on the
  port of the discovery and on the ports of the data, and that the test of
  the whole link needs a native Linux host (WSL2 untested, its mirrored
  networking required).
- [ ] **Step 4: Commit** `build(devcontainer): run on the network of the
  host`. The owner rebuilds their devcontainer once the branch is merged.

## Task 4: The wifi component

**Files:**

- Create: `cpp/lib/wifi/CMakeLists.txt`; under
  `cpp/lib/wifi/include/wifi/`: `types/wifi_state.hpp`,
  `models/wifi_config.hpp`, `models/wifi_status.hpp`,
  `services/abs_wifi_driver.hpp`, `services/abs_wifi_driver_listener.hpp`,
  `services/abs_wifi_listener.hpp`, `services/wifi_manager.hpp`;
  `cpp/lib/wifi/src/services/wifi_manager.cpp`
- Create: `cpp/lib/wifi/tests/fake_wifi_driver.hpp`,
  `tests/test_wifi_manager.cpp`
- Modify: `cpp/CMakeLists.txt` (`add_subdirectory(lib/wifi)`)
- Docs: create `docs/architecture/components/wifi.md`; modify
  `docs/architecture/logical-components.md`

**Interfaces:**

- Produces:
  - `enum class WifiState : std::uint8_t { OFF, JOINING, CONNECTED };`
  - `struct WifiConfig { std::string_view ssid; std::string_view password; };`
  - `WifiStatus`, a struct: `WifiState state`, `std::uint32_t ipv4`,
    `std::int8_t rssi`, `std::uint8_t channel`.
    `ipv4` in host order, 0, `rssi` and `channel` 0 unless `CONNECTED`.
  - `AbsWifiDriver`: `enum class StartResult : std::uint8_t { OK, FAILED };`
    `StartResult start(AbsWifiDriverListener &listener)`;
    `void join(const WifiConfig &config)`, never waits, the outcome told to
    the listener.
  - `AbsWifiDriverListener`: `onConnected(std::uint32_t ipv4, std::int8_t rssi, std::uint8_t channel)`,
    `onDisconnected(std::uint16_t reason)`, `onAddressLost()`.
  - `AbsWifiListener`: `void onWifiChanged(const WifiStatus &status)`.
  - `WifiManager : act::foundation::AbsManager`:
    its constructor takes `time::TimeManager &time`, `diag::DiagManager &diag`,
    `AbsWifiDriver &driver`, `WifiConfig config`;
    `bool init() override`; `WifiStatus status() const`, from any task;
    `enum class AddListenerResult : std::uint8_t { OK, FULL };`
    `AddListenerResult addListener(AbsWifiListener &listener)`, before
    `init()`; `static constexpr std::size_t MAX_LISTENERS = 2;`
    `static constexpr time::Duration RECONNECT_DELAY = std::chrono::seconds(1);`
  - Targets: `quadrille-wifi` on every preset; `wifi-tests` on `linux`.

- [ ] **Step 1: Write the failing tests** in `test_wifi_manager.cpp`, with
  `FakeWifiDriver` recording the joins and letting the test call the
  listener, under a time the test moves and a capture of the logs:

  ```cpp
  TEST(WifiManager, AnEmptySsidLeavesTheWifiOff)
  // init() true, status OFF, no start, no join, one ERROR line.
  TEST(WifiManager, InitStartsTheDriverAndJoins)
  // one join with the SSID and the password given; status JOINING.
  TEST(WifiManager, AnAddressMakesItConnected)
  // onConnected(0xC0A8012A, -55, 6): status CONNECTED with them; each
  // listener told once; an INFO line holds "192.168.1.42", never the password.
  TEST(WifiManager, ADisconnectionJoinsAgainAfterTheDelay)
  // onDisconnected(201): JOINING at once, no join before RECONNECT_DELAY,
  // one join at RECONNECT_DELAY.
  TEST(WifiManager, TheSameFailureIsLoggedOncePerRun)
  // five onDisconnected(201): one line; then onDisconnected(15): one more;
  // then onConnected, onDisconnected(201): one more.
  TEST(WifiManager, AnAddressLostGoesBackToJoining)
  // onAddressLost(): JOINING, listeners told, no join (the station is
  // still associated: the driver gets an address again or disconnects).
  TEST(WifiManager, AThirdListenerIsRefused)
  TEST(WifiManager, ADriverThatFailsToStartFailsInit)
  ```

- [ ] **Step 2: Run them to check they fail.** `ctest --preset linux -R
  WifiManager`: build failure.

- [ ] **Step 3: Implement** `WifiManager`: a `time::Timeout` of the system
  clock calls a private `rejoin()`; the status is read and written under a
  short critical section or as one atomic word, since the driver and the
  time call it from their tasks; the reasons logged as numbers, the driver
  of a node free to log their names. Logger name: `wifi`.

- [ ] **Step 4: Run the tests.** All pass; `stm32f405` and `esp32c3`
  build (`quadrille-wifi` compiles there, linked by nobody yet).

- [ ] **Step 5: Docs.** `wifi.md` from the other component docs: its
  responsibility, its code, its variants (the driver of the module only),
  how it works inside (the loop, the states, the listeners, the logs), its
  rules not followed (CPP-7: the Wi-Fi of ESP-IDF allocates per packet);
  `logical-components.md`: `wifi` in the table (the connection of a node
  to the Wi-Fi network: joined, kept, and its state told) and in the
  diagram of the serving components, its arrow to the Wi-Fi network.

- [ ] **Step 6: Commit** `feat(wifi): add the manager of the Wi-Fi
  connection`.

## Task 5: The Wi-Fi of the module

**Files:**

- Create: `cpp/lib/wifi/include/wifi/esp32c3/esp_wifi_driver.hpp`,
  `src/esp32c3/esp_wifi_driver.cpp`
- Create: `cpp/config/wifi_values.hpp.in`, `cpp/cmake/wifi_values.cmake`
  (the function `quadrille_wifi_values(target)`)
- Create: `cpp/lib/wifi/tests/esp32c3/wifi_check.hpp`, `wifi_check.cpp`
- Create: `cpp/lib/wifi/tests/test_wifi_values.cpp`
- Modify: `cpp/config/default.cmake`, `cpp/lib/wifi/CMakeLists.txt`,
  `cpp/node/esp32c3/node.cmake`, `cpp/node/esp32c3/sdkconfig.defaults`
- Docs: `docs/process/build.md` (Configuration, the components of ESP-IDF),
  `docs/hardware/hardware.md` (the Wi-Fi module a station, its power save
  off)

**Interfaces:**

- Consumes: `AbsWifiDriver`, `WifiManager` (Task 4).
- Produces:
  - `EspWifiDriver : AbsWifiDriver` in `quadrille-wifi-esp32c3`.
  - `quadrille_wifi_values(<target> <ssid variable> <password variable>)`:
    generates `wifi/wifi_values.hpp` in the build directory of the target,
    holding `constexpr std::string_view WIFI_SSID` and `WIFI_PASSWORD`,
    escaped for C, and adds its directory to the target. It takes the names
    of the variables, not their values, so that a `;` is never split as a
    list.
  - In `wifi-esp32c3-check`:
    `bool startCheckWifi(time::TimeManager &time, diag::DiagManager &diag)`:
    starts a `WifiManager` over `EspWifiDriver` with the generated values,
    waits for `CONNECTED` at most `WIFI_WAIT_MS` = 30 000, prints the
    status, returns whether it connected.

- [ ] **Step 1: Write the failing test** `WifiValues.AnyCharacterSurvives`:
  `wifi-tests` gets a header from `quadrille_wifi_values()` fed the SSID
  `my "net"; \ x` and the password `p@ss "w;rd" \\ end`, set in
  `lib/wifi/CMakeLists.txt` for this test target only, in bracket arguments
  (`[=[...]=]`) so that CMake reads them as written; the test compares both
  with the same strings written as C++ raw literals.
- [ ] **Step 2: Run it to check it fails.**
- [ ] **Step 3: Implement** `quadrille_wifi_values()`: `string(REPLACE)`
  of `\` then `"`, then `configure_file(@ONLY)`. `default.cmake` sets
  `QUADRILLE_WIFI_SSID` and `QUADRILLE_WIFI_PASSWORD` to `""`, with the
  comment of the spec's Configuration.
- [ ] **Step 4: Run it to check it passes.**
- [ ] **Step 5: Implement** `EspWifiDriver`: `start()` runs `esp_netif_init()`,
  `esp_event_loop_create_default()`, `esp_netif_create_default_wifi_sta()`,
  `esp_wifi_init()`, `esp_wifi_set_mode(WIFI_MODE_STA)`,
  `esp_wifi_start()`, `esp_wifi_set_ps(WIFI_PS_NONE)`, and registers
  `WIFI_EVENT_STA_DISCONNECTED`, `IP_EVENT_STA_GOT_IP`,
  `IP_EVENT_STA_LOST_IP`; `join()` sets the station config (WPA2 at the
  least when a password is given, open when it is empty) and calls
  `esp_wifi_connect()`. Each event calls the listener, from the task of
  the default loop; the RSSI and the channel from `esp_wifi_sta_get_ap_info()`.
  The NVS: initialise it in `start()` (`nvs_flash_init()`, erased and again
  on `ESP_ERR_NVS_NO_FREE_PAGES`), unless its use by the Wi-Fi can be
  turned off in `sdkconfig.defaults` in v6.1.1; say which in a comment.
- [ ] **Step 6:** `node.cmake` adds `esp_wifi esp_netif esp_event lwip`
  (and `nvs_flash` if used); `sdkconfig.defaults` sets
  `CONFIG_LWIP_UDP_RECVMBOX_SIZE=32` and, if the image of
  `esp32c3-board-check` passes the app partition, the table of a large
  single program; check each key against the Kconfig of v6.1.1.
- [ ] **Step 7:** `wifi-esp32c3-check`: `startCheckWifi()`, linked with
  `quadrille_wifi_values()`; not yet called.
- [ ] **Step 8: Build** `esp32c3` and the module check: no warning; the
  size of the image printed by the build is under its partition.
- [ ] **Step 9: Docs**, then **commit** `feat(wifi): join the Wi-Fi
  network on the module`.

## Task 6: `EspUdpLink`

**Files:**

- Create: `cpp/lib/datalink/include/datalink/esp32c3/esp_udp_link.hpp`,
  `src/esp32c3/esp_udp_link.cpp`
- Modify: `cpp/lib/datalink/CMakeLists.txt` (`quadrille-datalink-esp32c3`
  links `idf::lwip`)
- Docs: `datalink.md` (Variants: `EspUdpLink`, its TBD gone; Rules not
  followed: CPP-7)

**Interfaces:**

- Consumes: `AbsLink::broadcast()` (Task 1).
- Produces: `EspUdpLink(std::uint16_t discoveryPort)`;
  `std::uint32_t EspUdpLink::minimumFreeStackBytes() const`, as
  `EspUartLink`; `static Neighbour EspUdpLink::NeighbourOf(std::uint32_t ipv4, std::uint16_t port)`,
  the same layout as `UdpLink::NeighbourOf()`.

- [ ] **Step 1: Implement** as `UdpLink` of Task 2, over the sockets of
  lwIP: both sockets with `SO_BROADCAST` (lwIP sends and receives a
  broadcast only then), the discovery one with `SO_REUSEADDR`;
  `broadcast()` to `255.255.255.255`; no naming by the loopback (one
  interface); a static receive task made by `start()`, waiting on both
  sockets with `select()`, at `configMAX_PRIORITIES - 4`, its stack
  measured; a send that fails, no address yet included, refused and logged
  once per run.
- [ ] **Step 2: Build** `esp32c3`: no warning. Its run is Task 9.
- [ ] **Step 3: Docs**, then **commit** `feat(datalink): add the UDP link
  of the Wi-Fi module`.

## Task 7: The speed test on three paths

**Files:**

- Modify: `cpp/lib/datalink/tests/speed_test_settings.hpp`,
  `tests/link_speed_test.hpp`
- Modify: `cpp/lib/datalink/include/datalink/models/node_layer_counters.hpp`,
  `src/services/node_layer.cpp` (`relayed`)
- Create: `cpp/lib/datalink/tests/link_relay_node.hpp`
- Create: `cpp/lib/datalink/tests/linux/ground_speed_check.hpp`,
  `ground_speed_check.cpp`; `cpp/check/linux/ground_speed_check_main.cpp`
- Modify: `cpp/lib/datalink/CMakeLists.txt`, `cpp/check/linux/CMakeLists.txt`
- Test: `cpp/lib/datalink/tests/test_link_speed_test.cpp`,
  `tests/test_node_layer.cpp`
- Docs: `datalink.md` (the speed test on three paths), `build.md`
  (`ground-speed-check` in the targets and the commands)

**Interfaces:**

- Produces:
  - `enum class SpeedTestPath : std::uint8_t { UART, WIFI, CHAIN };`
    `constexpr SpeedTestPath SPEED_TEST_PATH = SpeedTestPath::UART;`
    `constexpr bool GROUND_SENDS = true;` `speedTestSends(BACKEND)` reads
    it.
  - `constexpr std::optional<NodeType> speedTestPeer(NodeType self, SpeedTestPath path)`:
    the other end for an end of the path; none for a node not an end (the
    gateway on `CHAIN` relays). A `static_assert` refuses a path whose ends
    both do not send.
  - `LinkSpeedTestOptions::timing` (`LinkTiming`), used for its link;
    `baud` 0 means no UART on the path: no theoretical, no share.
  - `NodeLayerCounters::relayed`: messages given to the route of a node
    other than this one.
  - `LinkRelayNode`: its constructor takes `time::TimeManager &`,
    `diag::DiagManager &`, `AbsDatalinkDriver &`,
    `std::array<LinkConfig, 2> links`, `NodeIdentity self`,
    `std::uint32_t peerWaitMs`;
    `LinkRelayResult run(void (*sleep)(std::uint32_t))`, with
    `struct LinkRelayResult { bool endsMet; std::uint32_t relayed; };`. It
    waits for a node of each type of the two ends of `CHAIN`, then runs
    until `relayed` has not moved for `LinkSpeedTest::IDLE_END_MS`, or
    `RUN_BOUND_MS`; it logs the counters of its manager, each link layer
    and each transport.
  - `bool runGroundSpeedTest(std::uint16_t discoveryPort)` in
    `datalink-linux-check`; program `ground-speed-check`, exit 0 when it
    passed.

- [ ] **Step 1: Write the failing tests**:

  ```cpp
  TEST(SpeedTestSettings, ThePeersOfEachPath)
  // UART: FC<->GATEWAY; WIFI: GATEWAY<->BACKEND, FC none; CHAIN:
  // FC<->BACKEND, GATEWAY none.
  TEST(NodeLayer, ARelayedMessageIsCounted)
  TEST_F(LinkSpeedTestPair, OverUdpTiming)
  // the pair of MemoryLink, not framed, UDP_TIMING, both ways: passes; the
  // report says no theoretical.
  TEST(LinkSpeedTest, ThroughARelay)
  // FC and ground each a LinkSpeedTest, a LinkRelayNode between them over
  // two pairs of MemoryLink, the UART one framed with a bit flipped in ten:
  // both pass, the relay meets both ends and relayed > 0.
  ```

- [ ] **Step 2: Run them to check they fail.**
- [ ] **Step 3: Implement** the interfaces above; `LinkSpeedTest` builds its
  `LinkConfig` from `options.timing`; the report prints the path; the
  ground check makes a `UdpLink{diag, discoveryPort}`, a
  `ThreadDatalinkDriver`, an identity and a start of `drawRandomNumber()`,
  type `BACKEND`, peer from `speedTestPeer()`, `UDP_TIMING`, `baud`
  `SPEED_TEST_BAUD` on `CHAIN` and 0 on `WIFI`, `peerWaitMs` 60 000; on
  `UART` it logs that it is not on the path and returns true. Its logs go
  to a `StdoutLogSink`. Its `main` passes `QUADRILLE_DATALINK_PORT`.
- [ ] **Step 4: Run the tests** with `-j8`; build `linux`: the program is
  built, not run.
- [ ] **Step 5: Docs**, then **commit** `test(datalink): run the speed test
  on the Wi-Fi and through the relay`.

## Task 8: The test programs

**Files:**

- Create: `cpp/lib/datalink/tests/esp32c3/udp_speed_check.cpp`,
  `relay_check.cpp`
- Modify: `cpp/lib/datalink/tests/esp32c3/datalink_check.hpp`,
  `uart_speed_check.cpp`; `tests/stm32f405/uart_speed_check.cpp`
- Modify: `cpp/check/esp32c3/main.cpp`, `CMakeLists.txt`;
  `cpp/check/stm32f405/main.cpp`
- Docs: `docs/process/tests.md` (the tests of the whole link, their manual
  tests, the procedure of the spec's Running the tests)

**Interfaces:**

- Consumes: `startCheckWifi()` (Task 5), `EspUdpLink` (Task 6),
  `speedTestPeer()`, `LinkRelayNode` (Task 7).
- Produces, in `datalink_check.hpp`: `bool runUdpSpeedTest()`, the speed
  test over `EspUdpLink{QUADRILLE_DATALINK_PORT}` to the ground, as
  `runUartSpeedTest()` is over the UART; `bool runRelay()`, the relay over
  `EspUartLink{SPEED_TEST_BAUD}` and `EspUdpLink`, its result `endsMet`.
  `datalink-esp32c3-check` gets `QUADRILLE_DATALINK_PORT` as a compile
  definition, as the programs of the laptop do.

- [ ] **Step 1:** `esp32c3-board-check` runs the check of `time`, the
  check of `datalink` in memory, then by `SPEED_TEST_PATH`, with
  `if constexpr`: `UART`, `runUartSpeedTest()`; `WIFI`,
  `startCheckWifi()` then `runUdpSpeedTest()`; `CHAIN`, `startCheckWifi()`
  then `runRelay()`. A Wi-Fi that did not connect is a `FAILED`, and the
  test after it does not run.
- [ ] **Step 2:** `stm32f405-board-check`: the peer of `runUartSpeedTest()`
  is `speedTestPeer(FLIGHT_CONTROLLER, SPEED_TEST_PATH)`; on `WIFI` it logs
  that the board is not on the path and passes.
- [ ] **Step 3: Build** the three presets and the module check, each path
  set in turn in `speed_test_settings.hpp`, then back to `UART`: no
  warning, the image under its partition.
- [ ] **Step 4: Docs**, then **commit** `test(datalink): run the whole link
  from the test programs of the boards`.

## Task 9: The runs

Manual, with the owner, the boards plugged in and the module on the
network; nothing is committed but the docs.

- [ ] **Step 1: On the laptop**, in `quadrille-udp-dev`: five
  `discovery-check`, one `backend` and four `flight-controller`, started
  together, each expecting 4, for 10 s: all five exit 0. Then one stopped
  and started again during a run of the others: they log it lost, then
  appeared again. The module is powered off or flashed with a program
  that does not join the Wi-Fi, so that it is not counted.
- [ ] **Step 2: `UART`**, both ways: every record once, as on
  `feat/datalink-uart`; the share against the UART step's reports.
- [ ] **Step 3: `WIFI`**: one way, the other, both ways, with
  `ground-speed-check` started in the devcontainer.
- [ ] **Step 4: `CHAIN`**: one way, the other, both ways; at 921600, then
  at the baud rate that held in the UART step.
- [ ] **Step 5:** Report each run to the owner: passed or not, the
  throughputs, the counters that moved (`duplicates`, `secondAddress`,
  `neighboursFull`, `relayed`, the transports), the stacks left. A run that
  fails is debugged before the next. Frames late or lost on the module
  under load: try the task of lwIP above the task of `datalink`
  (`CONFIG_LWIP_TCPIP_TASK_PRIO`), and say so to the owner.
- [ ] **Step 6: Docs**: `datalink.md`, the row `gateway` - `backend` of
  Links, its TBD gone; in Debt, the discovery and the announcements that
  do not hold the 50 drones of QG-4, and the rework of the routing that
  will. **Commit** `docs(datalink): record the runs of the whole link`.
