# The levers of the throughput of `WIFI` — implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development
> (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use
> checkbox (`- [ ]`) syntax for tracking.

**Goal:** prepare three levers of the throughput of the UDP links, and the measure that reads
them, so that one bench session tells whether the round trip or the packets cap `WIFI`.

**Architecture:** the link layer measures the round trip of its `DATA` and takes its window from
its `LinkConfig`; the UDP links pack several blocks in one datagram, sent when full, when the
neighbour changes, or at the `flush()` the manager runs at the end of each turn; the speed test
gets a setting per lever and reports the round trips.

**Tech Stack:** C++20, GoogleTest, CMake presets `linux`, `stm32f405`, `esp32c3`; POSIX sockets on
the laptop, lwIP on the ESP32-C3.

**Spec:** [2026-12-10-datalink-udp-throughput-design.md](../specs/2026-12-10-datalink-udp-throughput-design.md)

## Global Constraints

- Load `rules/global.md`, `rules/contributing.md`, `rules/coding-rules/cpp.md`, and for the doc
  task `rules/coding-rules/markdown.md`. Read `docs/architecture/components/datalink.md` before
  the code of `datalink`.
- An interface (`Abs…`) has only pure virtual methods: `AbsLink::flush()` is pure virtual, and
  every class that implements `AbsLink` implements it, the test links included.
- Values, verbatim: `UDP_DATAGRAM_SIZE = 1400`; the format byte of a datagram `0xB1`; the one
  block size `ONE_BLOCK_DATAGRAM_SIZE = BLOCK_SIZE + 2`; `MAX_WINDOW = 63`; the default window
  `MAX_IN_FLIGHT_PER_NEIGHBOUR` (16). A block in a datagram is its length on one byte, 1 to
  `BLOCK_SIZE`, then its bytes.
- The UART links keep their framing; their `flush()` does nothing and returns 0.
- No old format kept: every UDP datagram, broadcast included, has the format byte.
- Commands, in the container of this worktree, from its root
  (`/home/tmagne/project/drone-quadrille/.claude/worktrees/datalink-udp`):
  `docker exec -u 1000 -w <root> quadrille-udp-dev bash -lc '<command>'`. Build
  `scripts/build.sh linux` (and `stm32f405`, `esp32c3`, `esp32c3 esp32c3-board-check` where a
  task says so); tests `cd cpp && ctest --preset linux -j8`, or one binary
  `cpp/build/linux/lib/datalink/datalink-tests --gtest_filter=…`; lints `scripts/lint-cpp.sh`
  (about 10 minutes), `scripts/lint-markdown.sh`, `scripts/lint-message-ids.sh`. Run the lints
  with their exit status shown.
- Never touch the main checkout `/home/tmagne/project/drone-quadrille` nor the container
  `drone-quadrille_devcontainer-devcontainer-1`. Never print `cpp/config/local.cmake` nor the
  generated `wifi_values.hpp`. No push.
- Each commit ends with `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`; messages in
  the style of `git log` (`feat(datalink): …`, a body that says why).
- The boards are absent: nothing is flashed. Say in the report what only the boards can check.

## Review Focus

1. A datagram whose last block is cut, or whose length byte is 0 or past `BLOCK_SIZE`: dropped
   whole, counted once in `droppedMalformed`, no block given (Task 3, Task 5).
2. `stop()` with a datagram held: nothing sent after the stop, its blocks counted as refused at
   the next `flush()`; a start again sends nothing old (Task 5).
3. Blocks to two neighbours in turn, as a backend with several drones: each block reaches its own
   neighbour, in order (Task 5).
4. A window of 63 with the ids wrapping past 255: every envelope delivered once (Task 2).
5. A broadcast while a datagram is held: the beacon goes alone at once, the held datagram still
   goes at the flush (Task 5).

---

### Task 1: The round trip of a `DATA`

**Files:**

- Create: `cpp/lib/datalink/include/datalink/models/round_trips.hpp`
- Modify: `cpp/lib/datalink/include/datalink/models/link_layer_counters.hpp`,
  `cpp/lib/datalink/src/services/link_layer.cpp` (`onAck()`),
  `cpp/lib/datalink/include/datalink/services/link_layer.hpp` (class comment),
  `cpp/lib/datalink/tests/speed_report.hpp`
- Test: `cpp/lib/datalink/tests/test_link_layer.cpp`

**Interfaces:**

- Produces: `struct RoundTrips { std::uint32_t count{}; time::Duration total{};
  time::Duration shortest{}; time::Duration longest{}; }` and
  `LinkLayerCounters::roundTrips` (last field). `shortest` and `longest` are 0 while `count`
  is 0.

- [ ] **Step 1: Write the failing tests**, with `LinkLayerPair` and `UDP_TIMING`:
  - `TEST(LinkLayer, ARoundTripIsMeasuredForADataAcknowledgedAtItsFirstSend)`: A sends one
    `ACKED` envelope at `T0 + LATER`; B's blocks are delivered at `T0 + LATER + 30 ms`, then
    A's at `T0 + LATER + 40 ms`. Expect `roundTrips.count == 1`, `total == shortest ==
    longest == 40 ms`.
  - `TEST(LinkLayer, TheShortestAndTheLongestRoundTripsAreKept)`: two envelopes acknowledged
    after 20 ms and 50 ms: `count == 2`, `total == 70 ms`, `shortest == 20 ms`,
    `longest == 50 ms`.
  - `TEST(LinkLayer, ADataSentAgainIsNotMeasured)`: `linkA.dropNext(1, LinkKind::DATA)`, the
    retry after `ackTimeout` is acknowledged: `count == 0`.
  - `TEST(LinkLayer, ADataThatFailsIsNotMeasured)`: B mute until the frame fails: `count == 0`.
- [ ] **Step 2: Run them; they fail** (no `roundTrips`).
- [ ] **Step 3: Implement.** In `onAck()`, before freeing the frame: when `sends == 1`, add
  `now - firstSent` to `m_counters.roundTrips`. `onAck()` gets `now`. Update the comment of
  `LinkLayerCounters` ("what a link layer dropped or refused, and the round trips it measured")
  and the class comment of `LinkLayer`.
- [ ] **Step 4: Report it.** `reportLinkCounters()` logs four lines: `link layer: roundTrips`
  count, `link layer: roundTripMeanUs`, `link layer: roundTripShortestUs`,
  `link layer: roundTripLongestUs`, in microseconds as `std::uint32_t`; the mean is 0 with no
  round trip.
- [ ] **Step 5: Build `linux`, run `datalink-tests`; all pass. Commit**
  `feat(datalink): measure the round trip of a DATA acknowledged at its first send`.

### Task 2: The window of a link

**Files:**

- Modify: `cpp/lib/datalink/include/datalink/constants/datalink_constants.hpp` (`MAX_WINDOW`),
  `cpp/lib/datalink/include/datalink/models/link_config.hpp`,
  `cpp/lib/datalink/include/datalink/services/link_layer.hpp`,
  `cpp/lib/datalink/src/services/link_layer.cpp`,
  `cpp/lib/datalink/src/services/datalink_manager.cpp` (construction, `areValid()`),
  `cpp/lib/datalink/tests/link_layer_pair.hpp`
- Test: `cpp/lib/datalink/tests/test_link_layer.cpp`,
  `cpp/lib/datalink/tests/test_datalink_manager.cpp`

**Interfaces:**

- Produces: `constexpr std::size_t MAX_WINDOW = 63;`; `LinkConfig::window`
  (`std::size_t`, default `MAX_IN_FLIGHT_PER_NEIGHBOUR`, after `timing`); `LinkLayer(std::uint8_t
  index, AbsLink &link, LinkTiming timing, std::size_t window, std::uint32_t ownStart,
  LinkLayerStorage storage)`, which asserts `1 <= window <= MAX_WINDOW`;
  `LinkLayerPair(LinkTiming timing = UDP_TIMING, std::size_t window =
  MAX_IN_FLIGHT_PER_NEIGHBOUR)`, its storage sized for `NEIGHBOURS * MAX_WINDOW`.

- [ ] **Step 1: Write the failing tests.**
  - `TEST(LinkLayer, TheWindowOfTheLinkCapsTheDataInFlight)`: a pair of window 40, B mute: 40
    sends `OK`, the 41st `WINDOW_FULL`, `hasRoom()` false.
  - `TEST(LinkLayer, AWindowOfMaxWindowDeliversEveryEnvelopeOnceAcrossTheWrapOfTheIds)`: a pair
    of window `MAX_WINDOW`, 300 envelopes numbered, the window kept full, one `DATA` in 7
    dropped (`loseAtRandom` of `DATA` 1 in 7, fixed seed): no number delivered twice, and the
    numbers delivered plus `failedAfterRetries` make 300.
  - `TEST(DatalinkManager, ALinkWithAWindowOutOfRangeIsRefused)` (in the style of the tests of
    `init()` there): windows 0 and `MAX_WINDOW + 1` make `init()` fail; `MAX_WINDOW` passes.
- [ ] **Step 2: Run them; they fail.**
- [ ] **Step 3: Implement.** `windowHasRoom()` uses the window of the layer in place of
  `MAX_IN_FLIGHT_PER_NEIGHBOUR`; a `static_assert(MAX_WINDOW < IDS_BELOW)` in `link_layer.cpp`.
  The manager passes `links[i].window`; `areValid()` refuses a window outside 1 to
  `MAX_WINDOW`, and its error line says so. Every comment that names
  `MAX_IN_FLIGHT_PER_NEIGHBOUR` as the cap of a layer now names the window of its link.
- [ ] **Step 4: Build `linux`, run every test; all pass. Commit**
  `feat(datalink): take the window of a link layer from its link`.

### Task 3: Packing and cutting a datagram

**Files:**

- Create: `cpp/lib/datalink/include/datalink/services/datagram_packer.hpp`,
  `cpp/lib/datalink/src/services/datagram_packer.cpp`,
  `cpp/lib/datalink/include/datalink/utilities/datagram_frame.hpp`
- Modify: `cpp/lib/datalink/include/datalink/constants/datalink_constants.hpp`
  (`UDP_DATAGRAM_SIZE`, `ONE_BLOCK_DATAGRAM_SIZE`), `cpp/lib/datalink/CMakeLists.txt`
- Test: `cpp/lib/datalink/tests/test_datagram_frame.cpp` (added to the test list)

**Interfaces:**

- Produces, in `namespace quadrille::datalink::framing` (`datagram_frame.hpp`):
  `constexpr std::uint8_t DATAGRAM_FORMAT = 0xB1;` and
  `template <class TCallback> [[nodiscard]] bool cutDatagram(std::span<const std::uint8_t>
  datagram, TCallback onBlock)`: checks the whole datagram first, the format byte, then each
  length 1 to `BLOCK_SIZE` and its bytes, ending exactly at the end, at least one block; then
  calls `onBlock(std::span<const std::uint8_t>)` per block, in order, and returns true; returns
  false and calls nothing otherwise.
- Produces `class DatagramPacker` (`datagram_packer.hpp`), which holds one datagram of at most
  `UDP_DATAGRAM_SIZE` bytes for one neighbour:
  `explicit DatagramPacker(std::size_t size)` (asserts `ONE_BLOCK_DATAGRAM_SIZE <= size <=
  UDP_DATAGRAM_SIZE`); `bool fits(Neighbour to, std::size_t blockSize) const` (empty, or the
  same neighbour and room for one length byte and the block);
  `void append(Neighbour to, std::span<const std::uint8_t> block)` (asserts `fits()`; the
  format byte first when empty); `bool empty() const`; `Neighbour destination() const`;
  `std::size_t blocks() const`; `std::span<const std::uint8_t> bytes() const`;
  `void clear()`.

- [ ] **Step 1: Write the failing tests** (`TEST(DatagramFrame, …)`):
  - `TwoBlocksPackedAreCutInOrder`: blocks `{1,2,3}` and `{4}` to one neighbour: `bytes()` is
    `{0xB1, 3, 1, 2, 3, 1, 4}`; `cutDatagram()` gives both, in order, and returns true.
  - `ABlockOfTheLargestSizeFitsInOneBlockDatagram`: a packer of `ONE_BLOCK_DATAGRAM_SIZE`
    takes one block of `BLOCK_SIZE`, then `fits()` is false for a block of 1.
  - `AnotherNeighbourDoesNotFit`: after a block to A, `fits(B, 1)` is false, `fits(A, 1)` true.
  - `TheDatagramIsFullAtItsSize`: a packer of 1400 takes five blocks of `BLOCK_SIZE`
    (`1 + 5 * 254 = 1271`), and `fits()` is false for a sixth.
  - `ADatagramOfAnotherFormatIsRefused`: `{0x08, 2, 0, 0, 0, 1}` (an old `BEACON`): false, no
    call.
  - `AZeroLengthIsRefused`, `ALengthPastABlockIsRefused` (`BLOCK_SIZE + 1`), `ACutBlockIsRefused`
    (`{0xB1, 3, 1, 2, 3, 2, 4}`: the second block cut, and no call for the first),
    `TheFormatByteAloneIsRefused` (`{0xB1}`), `AnEmptyDatagramIsRefused`.
- [ ] **Step 2: Run them; they fail** (no files).
- [ ] **Step 3: Implement** the two files and the constants: `UDP_DATAGRAM_SIZE = 1400`, below the
  1472 bytes of a UDP payload in one Wi-Fi frame; `ONE_BLOCK_DATAGRAM_SIZE = BLOCK_SIZE + 2`.
  `static_assert(BLOCK_SIZE <= 255)`: a length is one byte.
- [ ] **Step 4: Build `linux`, run the tests; all pass. Commit**
  `feat(datalink): pack several blocks in a datagram, and cut them out`.

### Task 4: `flush()` from the manager to the links

**Files:**

- Modify: `cpp/lib/datalink/include/datalink/services/abs_link.hpp`,
  `link_layer.hpp`/`.cpp` (`LinkLayer::flush()`), `datalink_manager.hpp`/`.cpp` (`LinkPort`,
  end of `onWakeUp()`), the UART links `stm32f405/usart1_link.*` and `esp32c3/esp_uart_link.*`,
  `tests/memory_link.hpp`, the test links in `tests/test_link_speed_test.cpp` and
  `tests/test_datalink_manager.cpp`; `UdpLink` and `EspUdpLink` get a `flush()` that does
  nothing and returns 0 until Task 5.
- Test: `tests/test_link_layer.cpp`, `tests/test_datalink_manager.cpp`

**Interfaces:**

- Produces: `[[nodiscard]] virtual std::size_t AbsLink::flush() = 0;` — "Send what the link
  holds; called by the thread that sends, at the end of each of its turns. Returns the blocks
  the transport refused since the last flush that send() had answered OK". `void
  LinkLayer::flush()`, which adds that count to `transportRefused`. `LinkPort::flush()`
  releases the lock of the manager around the call, as `send()` does. `onWakeUp()` flushes
  every link layer after their `process()`.

- [ ] **Step 1: Write the failing tests.**
  - `TEST(LinkLayer, TheBlocksTheLinkRefusesAtTheFlushAreCounted)`: a small link in the test
    whose `flush()` returns 3: after `layer.flush()`, `transportRefused == 3`.
  - `TEST(DatalinkManager, EachTurnFlushesEveryLinkAfterItsSends)`: a recording link counts the
    sends and the flushes: after a turn that sends a message, one flush came after the last
    send.
  - `TEST(DatalinkManager, AFlushIsCalledWithTheLockReleased)`, with the `LockCheckingLink` of
    that file.
- [ ] **Step 2: Run them; they fail.**
- [ ] **Step 3: Implement.** `MemoryLink::flush()` returns 0: it gives each block at once.
- [ ] **Step 4: Build `linux`, `stm32f405`, `esp32c3`; run every test; all pass. Commit**
  `feat(datalink): flush every link at the end of each turn`.

### Task 5: The UDP links pack their blocks

**Files:**

- Modify: `cpp/lib/datalink/include/datalink/models/transport_counters.hpp`
  (`droppedMalformed`), `include/datalink/linux/udp_link.hpp`, `src/linux/udp_link.cpp`,
  `include/datalink/esp32c3/esp_udp_link.hpp`, `src/esp32c3/esp_udp_link.cpp`,
  `tests/speed_report.hpp` (the line of `droppedMalformed`), every test that sends a raw
  datagram to a UDP link (`tests/test_udp_link.cpp`, and any other found by
  `grep -rn sendto cpp/lib/datalink/tests cpp/check`)
- Test: `cpp/lib/datalink/tests/test_udp_link.cpp`

**Interfaces:**

- Consumes: `DatagramPacker`, `framing::cutDatagram`, `framing::DATAGRAM_FORMAT` (Task 3);
  `AbsLink::flush()` (Task 4).
- Produces: `UdpLink(diag::DiagManager &diag, std::uint16_t discoveryPort, std::size_t
  datagramSize = UDP_DATAGRAM_SIZE)` and the same third parameter on `EspUdpLink`;
  `TransportCounters::droppedMalformed` (last field), "datagrams whose blocks do not cut: of
  another format, or damaged".

Behaviour, both links: `send()` refuses as today a block too long, to the port of the
discovery, before `start()` or after `stop()`; else it sends the held datagram first when the
block does not fit in it (its failure counted for the next flush), then appends the block, and
answers OK. `broadcast()` sends at once one datagram of the format byte and its block.
`flush()` sends the held datagram, clears it, and returns the blocks refused since the last
flush. `stop()` drops the held datagram and counts its blocks as refused for the next flush.
The receive side takes datagrams of up to `UDP_DATAGRAM_SIZE` bytes, whatever the size the
sender packs to, drops a longer one in `droppedOversize`, and one that does not cut in
`droppedMalformed`, logged once per second at most as the oversize ones are. On the module, the
held datagram and the receive buffer are members, not on a stack.

- [ ] **Step 1: Write the failing tests** (`TEST_F(UdpLinkTest, …)`), receiving with a raw
  socket where the datagram itself is checked, with a second `UdpLink` elsewhere:
  - `SendHoldsTheBlocksUntilTheFlush`: two blocks to one peer: nothing received before
    `flush()`; after it, one datagram `{0xB1, len, …, len, …}`, and `flush()` returned 0.
  - `ABlockThatDoesNotFitSendsTheHeldDatagramFirst`: a link of `ONE_BLOCK_DATAGRAM_SIZE`:
    each send of a second block sends the first alone.
  - `BlocksToTwoNeighboursInTurnReachEachItsOwn`: blocks to A, B, A, B, then a flush: A gets its
    two blocks in order, B its two, each in its own datagrams.
  - `ABroadcastGoesAloneAtOnceWhileADatagramIsHeld`: a block held for A, a broadcast: the
    broadcast is received at once with the format byte; A's block only after the flush.
  - `ADatagramOfTheOldFormatIsDroppedAndCounted`: a raw `{0x08, 2, 0, 0, 0, 1}`: no block,
    `droppedMalformed == 1`.
  - `ADatagramWithACutBlockIsDroppedWhole`: `{0xB1, 3, 1, 2, 3, 2, 4}`: no block at all,
    `droppedMalformed == 1`.
  - `StopDropsTheHeldDatagramAndCountsItsBlocks`: two blocks held, `stop()`, `start()`:
    nothing received, the next `flush()` returns 2.
  - Rework the tests of one datagram per block: `DeliversABlockOfTheLargestSize`,
    `ADatagramLongerThanABlockIsDroppedAndCounted` (now longer than `UDP_DATAGRAM_SIZE`), and
    those that send raw datagrams, to the new format.
- [ ] **Step 2: Run them; they fail.**
- [ ] **Step 3: Implement** in `UdpLink`, then the same in `EspUdpLink` (no laptop test: build
  `esp32c3` and `esp32c3 esp32c3-board-check`). Their class comments say a datagram carries
  several blocks.
- [ ] **Step 4: Build every preset and the module check; run every test, the ones over UDP
  (`test_datalink_over_udp.cpp`, `discovery-check` if a test runs it) included; all pass.
  Commit** `feat(datalink): carry several blocks in a UDP datagram`.

### Task 6: The settings and the report of the speed test

**Files:**

- Modify: `cpp/lib/datalink/tests/speed_test_settings.hpp`, `tests/link_speed_test.hpp`
  (`LinkSpeedTestOptions::window`, sizes), `tests/link_relay_node.hpp`, the programs that build
  a speed test or a relay: `tests/linux/ground_speed_check.cpp`,
  `tests/esp32c3/udp_speed_check.cpp`, `tests/esp32c3/uart_speed_check.cpp`,
  `tests/esp32c3/relay_check.cpp`, the program of `tests/stm32f405/` that runs the speed test,
  `tests/test_link_speed_test.cpp`
- Test: `cpp/lib/datalink/tests/test_link_speed_test.cpp`

**Interfaces:**

- Consumes: `LinkConfig::window` (Task 2), the third parameter of the UDP links (Task 5),
  `RoundTrips` in the report (Task 1).
- Produces: `constexpr std::size_t SPEED_TEST_UDP_WINDOW = MAX_IN_FLIGHT_PER_NEIGHBOUR;` and
  `constexpr std::size_t SPEED_TEST_DATAGRAM_SIZE = UDP_DATAGRAM_SIZE;` with
  `static_assert`s of their ranges; `LinkSpeedTestOptions::window`.

The UDP links of a speed test take `SPEED_TEST_UDP_WINDOW` and `SPEED_TEST_DATAGRAM_SIZE`; the
UART links keep `MAX_IN_FLIGHT_PER_NEIGHBOUR`. `LinkSpeedTest` sizes `IN_FLIGHT` to the
largest window it may take, `std::max(SPEED_TEST_UDP_WINDOW, MAX_IN_FLIGHT_PER_NEIGHBOUR)`,
and `RECEIVED` to two of them. The relay keeps a window of `MAX_IN_FLIGHT_PER_NEIGHBOUR` on
both its links, whatever `SPEED_TEST_UDP_WINDOW`, for the RAM of the module; its UDP link takes
`SPEED_TEST_DATAGRAM_SIZE`. The comment at the top of `speed_test_settings.hpp` says so. The
report logs the window and the datagram size of the run, and the round trips (Task 1).

- [ ] **Step 1: Write the failing test** `TEST(LinkSpeedTestPair, OneWayWithTheLargestWindow)`:
  the pair over `MemoryLink`, window `MAX_WINDOW`, one way: the verdict is PASSED and the
  report holds a line `link layer: roundTrips` with a count above 0.
- [ ] **Step 2: Run it; it fails.**
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Build every preset and the module check; run every test; all pass. Commit**
  `feat(datalink): set the window and the datagram size of a speed test`.

### Task 7: The docs

**Files:**

- Modify: `docs/architecture/components/datalink.md`,
  `docs/decisions/0005-the-protocol-of-datalink.md`, and the doc of the speed test procedure
  wherever `datalink.md` or `docs/process/` holds it.

- [ ] **Step 1:** In `datalink.md`: the round trips of the link layer and the window of a link;
  the format of a UDP datagram, the flush of a turn, `droppedMalformed`; the two settings of
  the speed test and the bench runs of the spec (16, 32 and 63, one block and 1400 bytes, how
  to read them); the risks: nothing of it checked on the boards; the relay keeps 16; the next
  cap, the window of the reliable delivery. Remove what says one datagram is one block.
- [ ] **Step 2:** ADR-0005, still proposed: over UDP, a datagram carries several blocks, after a
  format byte.
- [ ] **Step 3:** `scripts/lint-markdown.sh` passes. Commit
  `docs(datalink): the round trip, the window of a link and the datagrams of several blocks`.
