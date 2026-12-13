# The logs of the boards on the ground: implementation plan <!-- omit from toc -->

Read by: whoever builds this step, task by task, and its reviewers.
Changed: while this step is built, after the owner's approval. A work
document: the lasting design goes to the docs of Task 6.

> **For agentic workers:** REQUIRED SUB-SKILL: Use
> superpowers:subagent-driven-development or superpowers:executing-plans to
> implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for
> tracking.

**Goal:** the flight controller board and the Wi-Fi module start `datalink`
and send their log lines to the `backend`, the module relaying those of
the board.

**Architecture:** the existing pieces, started in the `main.cpp` of each
program, as the simulated drone and the `backend` do. Each board reads its
identity from its hardware, through a function of the target of its node
in `datalink`, over portable code unit tested on the laptop.

**Tech Stack:** C++20, CMake presets `linux`, `stm32f405` (FreeRTOS, CMSIS
and LL), `esp32c3` (ESP-IDF), GoogleTest.

**Spec:**
[2026-12-13-board-logs-to-ground-design.md](../specs/2026-12-13-board-logs-to-ground-design.md).
Read it first, then [AGENTS.md](../../../AGENTS.md), "Code work".

## Table of contents <!-- omit from toc -->

- [Global constraints](#global-constraints)
- [Review focus](#review-focus)
- [Task 1: the identity from the hardware, portable](#task-1-the-identity-from-the-hardware-portable)
- [Task 2: the identity of the flight controller board](#task-2-the-identity-of-the-flight-controller-board)
- [Task 3: the identity of the Wi-Fi module](#task-3-the-identity-of-the-wi-fi-module)
- [Task 4: the program of the board sends its lines](#task-4-the-program-of-the-board-sends-its-lines)
- [Task 5: the gateway relays and sends its lines](#task-5-the-gateway-relays-and-sends-its-lines)
- [Task 6: the docs](#task-6-the-docs)
- [Task 7: the bench](#task-7-the-bench)

## Global constraints

- Everything written is in English
  ([R-1](../../../rules/global.md#r-1-english-everywhere)).
- The C++ rules of [cpp.md](../../../rules/coding-rules/cpp.md): no
  allocation on a board once started (CPP-7), the managers started in
  order (CPP-21), a failure logged where it is detected (CPP-18), Doxygen
  on every declaration, as the code around it.
- Commits follow Conventional Commits
  ([CONTRIB-1](../../../rules/contributing.md#contrib-1-conventional-commits)),
  each ending with `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
- Before a task is handed back: the presets it touches build
  (`scripts/build.sh <preset>`), `ctest --preset linux` passes from
  `cpp/`, and every lint script passes (`scripts/lint-cpp.sh`,
  `scripts/lint-markdown.sh`, `scripts/lint-message-ids.sh`).
- Values from the spec: `KEPT_LINES` 64 on each board; the UART between
  the boards at 921600 baud; the window of 16 on both links of the
  `gateway`; `QUADRILLE_DATALINK_PORT` for its UDP link.
- The `backend` and the simulated drone are not changed.

## Review focus

1. The `backend` not running when the boards power up: the lines are held
   and reach the file once it starts (Task 7, step 4).
2. The Wi-Fi module reset while the board runs: the lines of the board
   keep reaching the file once it is back (Task 7, step 5).
3. An SSID left empty: the `gateway` runs, its Wi-Fi off, logs the error,
   and does not stop (Task 5, step 3).
   Ruling since: with no SSID, the `gateway` logs an error and runs
   without `datalink`, as lwIP is not started.
4. The RNG of the STM32 giving no word: the board logs the error on RTT
   and runs on without `datalink` (Task 4, step 2).
5. The heap of the module after the start of the Wi-Fi and of `datalink`:
   logged at start-up, the Wi-Fi still joining (Task 5, step 2; Task 7).

---

### Task 1: the identity from the hardware, portable

**Files:**

- Create: `cpp/lib/datalink/include/datalink/utilities/hardware_identity.hpp`
- Create: `cpp/lib/datalink/src/utilities/hardware_identity.cpp`
- Create: `cpp/lib/datalink/tests/test_hardware_identity.cpp`
- Modify: `cpp/lib/datalink/CMakeLists.txt` (the source in
  `quadrille-datalink`, the test in `datalink-tests`)

**Interfaces:**

- Produces, in `quadrille::datalink`:
  - `[[nodiscard]] NodeId identityFromUniqueId(std::span<const std::uint32_t, 3> words);`
    the 64-bit FNV-1a of the 12 bytes of the three words, each word
    little-endian, the first word first (offset basis
    `0xcbf29ce484222325`, prime `0x100000001b3`).
  - `[[nodiscard]] NodeId identityFromMac(std::span<const std::uint8_t, 6> mac);`
    the six bytes in the low 48 bits, `mac[0]` the most significant, the
    high 16 bits zero.

- [ ] **Step 1: Write the failing tests**, `test_hardware_identity.cpp`:

```cpp
TEST(HardwareIdentity, UniqueIdIsTheFnv1aOfItsTwelveBytes)
{
    const std::array<std::uint32_t, 3> zero{0, 0, 0};
    EXPECT_EQ(identityFromUniqueId(zero), 0x5467b0da1d106495ULL);
    const std::array<std::uint32_t, 3> words{0x12345678, 0x9ABCDEF0, 0x0F1E2D3C};
    EXPECT_EQ(identityFromUniqueId(words), 0xae11aae9b6bcd9f1ULL);
}

TEST(HardwareIdentity, UniqueIdsThatDifferByOneBitDiffer)
{
    const std::array<std::uint32_t, 3> a{0x12345678, 0x9ABCDEF0, 0x0F1E2D3C};
    const std::array<std::uint32_t, 3> b{0x12345679, 0x9ABCDEF0, 0x0F1E2D3C};
    EXPECT_NE(identityFromUniqueId(a), identityFromUniqueId(b));
}

TEST(HardwareIdentity, MacFillsTheLow48BitsFirstByteHighest)
{
    const std::array<std::uint8_t, 6> mac{0x34, 0x85, 0x18, 0x01, 0x02, 0xFF};
    EXPECT_EQ(identityFromMac(mac), 0x0000'3485'1801'02FFULL);
}
```

- [ ] **Step 2: Build and run, to see them fail**

Run: `scripts/build.sh linux` then, from `cpp/`,
`ctest --preset linux -R HardwareIdentity`.
Expected: the build fails, `identityFromUniqueId` not declared.

- [ ] **Step 3: Implement both functions** in `hardware_identity.cpp`.

- [ ] **Step 4: Build and run the tests**

Run: `scripts/build.sh linux`, then `ctest --preset linux` from `cpp/`.
Expected: all pass, the three new ones included.

- [ ] **Step 5: Lint and commit**

Run: `scripts/lint-cpp.sh`. Expected: no issue.
Commit: `feat(datalink): the identity of a node from its hardware`.

### Task 2: the identity of the flight controller board

**Files:**

- Create: `cpp/lib/datalink/include/datalink/stm32f405/hardware_identity.hpp`
- Create: `cpp/lib/datalink/src/stm32f405/hardware_identity.cpp`
- Modify: `cpp/lib/datalink/CMakeLists.txt` (the source in
  `quadrille-datalink-stm32f405`)
- Modify: `cpp/lib/datalink/tests/stm32f405/uart_speed_check.cpp` (its RNG
  code replaced by the library's)

**Interfaces:**

- Consumes: `identityFromUniqueId()` (Task 1).
- Produces, in `quadrille::datalink`:
  - `[[nodiscard]] std::optional<std::uint32_t> drawRandomWord();` a word
    of the RNG of the STM32: the RNG clocked and enabled, the word read as
    the speed check reads it today (`RNG_POLLS`, `RNG_TRIES`, a word of a
    seed or clock error dropped), then the RNG disabled and unclocked;
    `std::nullopt` when it gave none.
  - `[[nodiscard]] std::optional<NodeIdentity> readHardwareIdentity(NodeType type);`
    `.id` from the three words of the unique ID at `UID_BASE` of CMSIS,
    `.type` as given, `.start` from `drawRandomWord()`; `std::nullopt`
    when the RNG gave no word.

- [ ] **Step 1: Move the RNG code** of `uart_speed_check.cpp` (`rng()`,
  `rngInError()`, `restartRng()`, `drawWord()`, the clock and the enable
  of `drawIdentity()`) into `hardware_identity.cpp` as `drawRandomWord()`,
  and implement `readHardwareIdentity()`.

- [ ] **Step 2: Make the speed check use it**: its `drawIdentity()` draws
  its three words with `drawRandomWord()`; the check keeps a random
  identity, as today.

- [ ] **Step 3: Build and lint**

Run: `scripts/build.sh stm32f405`, `scripts/lint-cpp.sh`.
Expected: both pass; `stm32f405-board-check` still links.

- [ ] **Step 4: Commit**: `feat(datalink): read the identity of the flight controller board`.

### Task 3: the identity of the Wi-Fi module

**Files:**

- Create: `cpp/lib/datalink/include/datalink/esp32c3/hardware_identity.hpp`
- Create: `cpp/lib/datalink/src/esp32c3/hardware_identity.cpp`
- Modify: `cpp/lib/datalink/CMakeLists.txt` (the source in
  `quadrille-datalink-esp32c3`, and `idf::esp_hw_support` among its
  libraries if `esp_mac.h` and `esp_random.h` need it)

**Interfaces:**

- Consumes: `identityFromMac()` (Task 1).
- Produces, in `quadrille::datalink`:
  - `[[nodiscard]] std::optional<NodeIdentity> readHardwareIdentity(NodeType type);`
    `.id` from `esp_efuse_mac_get_default()`, `.type` as given, `.start`
    from `esp_random()`; `std::nullopt` when the MAC cannot be read. Its
    Doxygen says to call it once the Wi-Fi is started, so that
    `esp_random()` is truly random.

- [ ] **Step 1: Implement `readHardwareIdentity()`.**

- [ ] **Step 2: Build**

Run: `scripts/build.sh esp32c3`. Expected: passes (`lint-cpp.sh` leaves
`esp32c3` out; `clang-format` still checks the files: run it).

- [ ] **Step 3: Commit**: `feat(datalink): read the identity of the Wi-Fi module`.

### Task 4: the program of the board sends its lines

**Files:**

- Modify: `cpp/config/default.cmake`: `set(QUADRILLE_DATALINK_UART_BAUD 921600)`,
  with a comment as `QUADRILLE_DATALINK_PORT` has (the UART between the
  flight controller board and the Wi-Fi module; 2 Mbaud loses bytes on
  loose wires).
- Modify: `cpp/app/flight-controller/board/CMakeLists.txt`: links
  `quadrille-datalink-stm32f405` and `quadrille-diag-ground`, and
  `QUADRILLE_DATALINK_UART_BAUD=${QUADRILLE_DATALINK_UART_BAUD}` as a
  compile definition.
- Modify: `cpp/app/flight-controller/board/main.cpp`.

**Interfaces:**

- Consumes: `readHardwareIdentity()` (Task 2), `GroundLogSink`,
  `DatalinkManager`, `Usart1Link(std::uint32_t baud)`,
  `FreeRtosDatalinkDriver`, `DatalinkBuffers`, `ReliableSenderBuffers`.
- Produces: `QUADRILLE_DATALINK_UART_BAUD`, for Task 5.

- [ ] **Step 1: Write the program.** `time` and `diag` start in `main()`
  as today. A start-up task, static (`xTaskCreateStatic`, 4 KB of stack,
  the priority of the task of the checks of
  [check/stm32f405/main.cpp](../../../cpp/check/stm32f405/main.cpp)),
  made before the scheduler starts, then: `readHardwareIdentity(NodeType::FLIGHT_CONTROLLER)`;
  `DatalinkManager::init()` over one `Usart1Link{QUADRILLE_DATALINK_UART_BAUD}`,
  `UART_TIMING`, and `DatalinkBuffers<1, 16, 1, MAX_IN_FLIGHT_PER_NEIGHBOUR, 2 * MAX_IN_FLIGHT_PER_NEIGHBOUR>`;
  then a `GroundLogSink` over `ReliableSenderBuffers<1, KEPT_LINES>`,
  `KEPT_LINES = 64`, added with `addSink()`; then the line
  `flight-controller-board started, identity <NodeIdText>`; then it
  blocks for ever. Every object is static. `datalink` is started in a task
  as the speed check of the board starts it, which is measured on the
  board.

- [ ] **Step 2: The failures.** The identity not read, `datalink` or
  `addSink()` failing: an error logged on RTT, saying the lines stay on
  the board, and the task blocks; the program runs on. Nothing is
  started that is not used.

- [ ] **Step 3: Build and lint**

Run: `scripts/build.sh stm32f405`, `scripts/lint-cpp.sh`.
Expected: both pass. Report the RAM of `flight-controller-board` from the
size the build prints, or `arm-none-eabi-size` on its `.elf`.

- [ ] **Step 4: Commit**: `feat(flight-controller): send the lines of the board to the ground`.

### Task 5: the gateway relays and sends its lines

**Files:**

- Modify: `cpp/app/gateway/CMakeLists.txt`: links
  `quadrille-datalink-esp32c3`, `quadrille-diag-ground` and
  `quadrille-wifi-esp32c3`; `quadrille_wifi_values(gateway QUADRILLE_WIFI_SSID QUADRILLE_WIFI_PASSWORD)`;
  `QUADRILLE_DATALINK_PORT` and `QUADRILLE_DATALINK_UART_BAUD` as compile
  definitions.
- Modify: `cpp/app/gateway/main.cpp`.

**Interfaces:**

- Consumes: `readHardwareIdentity()` (Task 3),
  `QUADRILLE_DATALINK_UART_BAUD` (Task 4), `WifiManager`, `EspWifiDriver`,
  `WifiConfig{.ssid = WIFI_SSID, .password = WIFI_PASSWORD}`,
  `EspUartLink(std::uint32_t baud)`,
  `EspUdpLink(diag, QUADRILLE_DATALINK_PORT)`, `EspDatalinkDriver`,
  `GroundLogSink`.

- [ ] **Step 1: Write the program**, in `app_main()`, every object
  static, as the relay of
  [relay_check.cpp](../../../cpp/lib/datalink/tests/esp32c3/relay_check.cpp)
  makes them: `time`, `diag`, then `WifiManager::init()`, which starts
  lwIP and does not wait for the network; then
  `readHardwareIdentity(NodeType::GATEWAY)`; then `DatalinkManager`, two
  links, `EspUartLink{QUADRILLE_DATALINK_UART_BAUD}` with `UART_TIMING`
  first, `EspUdpLink` with `UDP_TIMING` second, over
  `DatalinkBuffers<2, 16, 4, 2 * MAX_IN_FLIGHT_PER_NEIGHBOUR, 4 * MAX_IN_FLIGHT_PER_NEIGHBOUR>`;
  then its `GroundLogSink` over `ReliableSenderBuffers<1, 64>`; then the
  line `gateway started, identity <NodeIdText>, heap free <bytes>`, from
  `esp_get_free_heap_size()`.

- [ ] **Step 2: The failures.** `WifiManager::init()` false, the identity
  not read, `datalink` or `addSink()` failing: an error logged on USB,
  then `app_main()` returns; what started keeps running.

- [ ] **Step 3: An SSID left empty**: `WifiManager` logs it and stays
  `OFF`, its `init()` true; the program goes on, `datalink` started, the
  UART relayed to no ground. Check it by reading `WifiManager::init()`;
  no build with an empty SSID is needed.
  Ruling since: the `gateway` logs an error and runs without `datalink`
  when no SSID is set, as lwIP is not started.

- [ ] **Step 4: Build**

Run: `scripts/build.sh esp32c3`; `scripts/lint-cpp.sh` for the format.
Expected: both pass.

- [ ] **Step 5: Commit**: `feat(gateway): relay the drone data and send the lines of the module`.

### Task 6: the docs

**Files:** the docs listed in
[Docs to update](../specs/2026-12-13-board-logs-to-ground-design.md#docs-to-update),
written by the rules of [documentation.md](../../../rules/documentation.md)
and [markdown.md](../../../rules/coding-rules/markdown.md): the design as
it is, never its progress (DOC-1); each value where it is used (DOC-10);
links to the files that hold the answer (DOC-3).

- [ ] **Step 1:** [diag.md](../../architecture/components/diag.md), "The
  log of the ground": the boards start `datalink` and send their lines;
  the TBD about the lines of the boards removed; their display time `+`
  then their system time until the ground gives them their offset; in
  Risks, the 64 lines, about 14 KB, held on the board, and the lock of
  `datalink` that `GroundLogSink::write()` takes, which a task of high
  priority that logs may wait for.
- [ ] **Step 2:** [datalink.md](../../architecture/components/datalink.md):
  in "Nodes", where each board reads its identity and draws its start
  number, the TBD removed; in "Links", the baud rate of the UART link,
  `QUADRILLE_DATALINK_UART_BAUD`; the capacities of the programs of the
  boards in "The memory", with the RAM measured in Tasks 4, 5 and 7.
- [ ] **Step 3:** [setup.md](../../process/setup.md#logs): the lines of
  the boards reach the log of the ground too, when the `backend` runs.
- [ ] **Step 4:** [tests.md](../../process/tests.md), "Manual tests": the
  test of the bench of Task 7.
- [ ] **Step 5:** `scripts/lint-markdown.sh` passes. Commit:
  `docs: the lines of the boards on the ground`.

### Task 7: the bench

Run by the controller, the board and the module wired on the UART and
plugged in, the J-Link on the board, the module on `/dev/ttyACM0`.

- [ ] **Step 1:** flash: `scripts/flash.sh stm32f405 flight-controller-board`,
  `scripts/flash.sh esp32c3 gateway`; reset the module.
- [ ] **Step 2:** start `cpp/build/linux/app/backend/backend <folder>`.
  Expected, in the log of the ground within a few seconds: a line of a
  `flight-controller` and a line of a `gateway`, `... started, identity
  <id>`, with `+` times, and `node appeared` for each in the lines of the
  `backend`.
- [ ] **Step 3:** reset each board (`scripts/logs.sh stm32f405` resets
  the board; the RTS line or the button the module). Expected: the same
  identity, a `restarted` node in the lines of the `backend`.
- [ ] **Step 4:** the `backend` stopped, the boards reset, 15 s, then the
  `backend` started again. Expected: the lines written meanwhile, the
  `started` lines included, in the new file.
- [ ] **Step 5:** the module reset while the board runs. Expected: the
  lines of the board reach the file again once the module is back.
- [ ] **Step 6:** read the RAM and the heap left: the `heap free` of the
  `gateway`, the size of the `.elf` of the board. Report them, with the
  result of each step, for the pull request.
