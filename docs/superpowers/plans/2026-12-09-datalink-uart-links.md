# The UART links of datalink, and their speed test: implementation plan <!-- omit from toc -->

Read by: whoever builds the UART links of `datalink` and their speed test
between the boards, task by task.
Changed: while this step is built, after the owner's approval. A work
document: the lasting design goes to the docs the tasks update.

> **For agentic workers:** REQUIRED SUB-SKILL: Use
> superpowers:subagent-driven-development (recommended) or
> superpowers:executing-plans to implement this plan task-by-task. Steps
> use checkbox (`- [ ]`) syntax for tracking.

**Goal:** a UART link on the flight controller board and on the Wi-Fi
module, and a speed test between the two boards that shows every record
arrives once, and the throughput against the theoretical one.

**Architecture:** `Usart1Link` (STM32, USART1, DMA both ways) and
`EspUartLink` (ESP32-C3, UART1, driver of ESP-IDF) implement `AbsLink`,
each with a receive task. `LinkSpeedTest`, in the tests of `datalink`,
runs one node over one link and sends through the reliable delivery; the
test program of each board runs it and logs its report on the terminal of
the board.

**Tech Stack:** C++20, CMake presets `linux`, `stm32f405`, `esp32c3`;
FreeRTOS; CMSIS and the LL of ST; ESP-IDF v6.1.1; nanopb; GoogleTest.

**Spec:**
[2026-12-09-datalink-uart-links-design.md](../specs/2026-12-09-datalink-uart-links-design.md):
read it with this plan.

## Table of contents <!-- omit from toc -->

- [Global Constraints](#global-constraints)
- [Commands](#commands)
- [Review Focus](#review-focus)
- [Task 1: The times of a UART](#task-1-the-times-of-a-uart)
- [Task 2: The records a reliable sender holds](#task-2-the-records-a-reliable-sender-holds)
- [Task 3: The pure parts of the UART links](#task-3-the-pure-parts-of-the-uart-links)
- [Task 4: The flight controller board at 168 MHz](#task-4-the-flight-controller-board-at-168-mhz)
- [Task 5: `Usart1Link`](#task-5-usart1link)
- [Task 6: `EspUartLink`](#task-6-espuartlink)
- [Task 7: `LinkSpeedTest`](#task-7-linkspeedtest)
- [Task 8: The test programs of the boards](#task-8-the-test-programs-of-the-boards)
- [Task 9: The runs on the boards](#task-9-the-runs-on-the-boards)

## Global Constraints

- Everything written is in English: code, comments, docs, commits
  ([R-1](../../../rules/global.md#r-1-english-everywhere)).
- The rules of [cpp.md](../../../rules/coding-rules/cpp.md) hold, among
  them: no exception, no RTTI on a board, no allocation on a board once
  started (CPP-7), a driver lives in a component and the node folder only
  boots (CPP-9), no `#if` per node (CPP-10), Doxygen on every declaration
  of a header (CPP-11), one class per file (CPP-17), a failure returned as
  an enum starting at `OK` (CPP-15).
- The drivers of the STM32 use CMSIS and the LL headers, no HAL
  ([ADR-0003](../../decisions/0003-cmsis-and-ll-drivers-on-the-stm32.md)).
- Commits follow Conventional Commits (CONTRIB-1), end with
  `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`, and go on the
  branch `feat/datalink-uart`. No worktree: the devcontainer mounts this
  checkout only.
- Wiring: USART1 TX PB6 (AF7), RX PB7 (AF7) on the board; `UART_NUM_1`
  TX GPIO4, RX GPIO3 on the module; 8N1, no flow control.
- The clock: HSE 8 MHz, PLL M = 4, N = 168, P = 2, Q = 7; AHB /1, APB1 /4,
  APB2 /2; flash 5 wait states, prefetch, instruction and data caches;
  regulator scale 1.
- `UART_TIMING`: `ackTimeout` 150 ms, `retries` 3, `keepaliveAfter`
  100 ms, `neighbourLostAfter` 800 ms, `helloPeriod` 50 ms.
- Priorities: on the board, the clocks `configMAX_PRIORITIES - 1`, the
  receive task of `Usart1Link` `- 2`, the task of `datalink` `- 3`; on the
  module, the clocks `- 3`, the receive task of `EspUartLink` `- 4`, the
  task of `datalink` `- 5`.
- The send ring of each link holds at least
  `MAX_IN_FLIGHT_PER_NEIGHBOUR * framing::STREAM_FRAME_SIZE` bytes and
  room for the small frames.
- The speed test: `RECORDS` = 2000 per sender; `TestSpeed` has the id 105;
  the run options are `SPEED_TEST_BAUD` (921600),
  `FLIGHT_CONTROLLER_SENDS`, `GATEWAY_SENDS` (both `true`), in one header.
- The report uses integers only: no `float` nor `double` formatted on a
  board. Products of bytes and milliseconds are `std::uint64_t`.
- Each doc the task changes follows
  [markdown.md](../../../rules/coding-rules/markdown.md) and
  [documentation.md](../../../rules/documentation.md): one fact in one
  place, the code not copied into the doc.

## Commands

Every command runs in the devcontainer, reached from the host by:

```sh
DX="docker exec -u dev -w /workspaces/quadrille drone-quadrille_devcontainer-devcontainer-1 bash -lc"
```

| What                   | Command                                                                                            |
| ---------------------- | -------------------------------------------------------------------------------------------------- |
| Build a preset         | `$DX 'scripts/build.sh linux'` (or `stm32f405`, `esp32c3`)                                         |
| Build the module check | `$DX 'scripts/build.sh esp32c3 esp32c3-board-check'`                                               |
| Unit tests, some       | `$DX 'cd cpp && ctest --preset linux -R <regex> --output-on-failure'`                              |
| Unit tests, all        | `$DX 'cd cpp && ctest --preset linux --output-on-failure'`                                         |
| Lint                   | `$DX 'scripts/lint-cpp.sh'`, `$DX 'scripts/lint-markdown.sh'`, `$DX 'scripts/lint-message-ids.sh'` |
| Flash                  | `$DX 'scripts/flash.sh <preset> <target>'`                                                         |

A task is done when its tests pass, every preset it touches builds with
no warning, and `lint-cpp.sh` and `lint-markdown.sh` pass.

## Review Focus

- A frame that wraps the end of the receive ring of the board, cut in two
  pieces by the position of the DMA, decodes intact: Task 3,
  `RingRead.WrapsTheEndOfTheRing`.
- A frame that wraps the end of the send ring goes out in two runs of the
  DMA, and a frame with no room is refused whole, nothing written: Task 3,
  `ByteRing.WrapsInTwoRuns` and `ByteRing.RefusesWholeWhenNoRoom`.
- A peer that never comes (board not wired, not flashed, another baud
  rate): the test of the module ends after its wait, reports no peer and
  fails; the counters still print: Task 7,
  `LinkSpeedTest.EndsWithNoPeer`.
- One way only: the node that only receives ends once it took `RECORDS`,
  and the node that only sends once its records are acknowledged, neither
  waiting for the bound of the run: Task 7, `LinkSpeedTest.OneWay`.
- The largest run, 2000 records of 192 bytes in 1 ms or in 120 s, gives a
  throughput and a share with no overflow: Task 7,
  `SpeedMath.NoOverflowAtTheBounds`.

---

## Task 1: The times of a UART

**Files:**

- Modify: `cpp/lib/datalink/include/datalink/constants/link_timings.hpp`
- Modify: `docs/architecture/components/datalink.md` (The values)

**Interfaces:**

- Produces: `UART_TIMING` as in [Global Constraints](#global-constraints).

- [ ] **Step 1:** Set `UART_TIMING.ackTimeout` to 150 ms and
  `neighbourLostAfter` to 800 ms; the other fields stay. Its comment says
  why: a round trip with a full window queued on each way, at 921600 baud.
- [ ] **Step 2:** Build `linux`, run every unit test. Expected: all pass;
  the tests name the times by `TIMING`, so none should need a change. A
  test that fails is fixed to name the time, not to hold a new number.
- [ ] **Step 3:** In [The values](../../architecture/components/datalink.md#the-values),
  the row `ackTimeout` says it covers a round trip with the window of the
  link queued on each way.
- [ ] **Step 4:** Lint, commit `fix(datalink): give the UART the time of a full window both ways`.

## Task 2: The records a reliable sender holds

**Files:**

- Modify: `cpp/lib/datalink/include/datalink/services/reliable_stream.hpp`,
  `cpp/lib/datalink/src/services/reliable_stream.cpp`
- Modify: `cpp/lib/datalink/include/datalink/services/reliable_sender_base.hpp`,
  `cpp/lib/datalink/src/services/reliable_sender_base.cpp`
- Test: `cpp/lib/datalink/tests/test_reliable_stream.cpp`,
  `cpp/lib/datalink/tests/test_type_senders.cpp`
- Modify: `docs/architecture/components/datalink.md` (Code, the reliable
  delivery)

**Interfaces:**

- Produces: `std::uint32_t ReliableStream::held() const` (the records the
  stream holds, 0 when closed); `std::uint32_t ReliableSenderBase::held() const`
  (the sum over its streams, read under the lock through
  `AbsDatalinkServicePort::runLocked()`, as `counters()`; same threading
  note as `counters()`).

- [ ] **Step 1: Write the failing tests**

```cpp
TEST(ReliableStream, HeldCountsTheRecordsUntilAcknowledged)
// open, push 3: held() == 3; onAck covering the first 2: held() == 1;
// close(): held() == 0.

TEST(TypeSenders, OneOfTypeSenderHeldDropsToZeroOnceAcknowledged)
// over the fixture of three managers: send 10 TestGround to the backend,
// held() == 10 right after the sends, then 0 once the backend took them.
```

- [ ] **Step 2:** Run `-R 'ReliableStream.Held|TypeSenders.OneOfTypeSenderHeld'`.
  Expected: fail to build, `held` not a member.
- [ ] **Step 3:** Add both `held()`. The stream counts its slots in use;
  the base sums its open streams.
- [ ] **Step 4:** Run them again, then every unit test. Expected: pass.
- [ ] **Step 5:** In [Code](../../architecture/components/datalink.md#code),
  the senders also tell the records they still hold.
- [ ] **Step 6:** Lint, commit `feat(datalink): tell the records a reliable sender still holds`.

## Task 3: The pure parts of the UART links

What the two links share, or compute, with no register: tested on the
laptop, in `quadrille-datalink`.

**Files:**

- Create: `cpp/lib/datalink/include/datalink/services/byte_ring.hpp`,
  `cpp/lib/datalink/src/services/byte_ring.cpp`
- Create: `cpp/lib/datalink/include/datalink/utilities/ring_read.hpp`,
  `cpp/lib/datalink/src/utilities/ring_read.cpp`
- Create: `cpp/lib/datalink/include/datalink/utilities/usart_divider.hpp`,
  `cpp/lib/datalink/src/utilities/usart_divider.cpp`
- Modify: `cpp/lib/datalink/include/datalink/models/transport_counters.hpp`
- Modify: `cpp/lib/datalink/CMakeLists.txt` (sources, tests)
- Test: `cpp/lib/datalink/tests/test_byte_ring.cpp`,
  `cpp/lib/datalink/tests/test_ring_read.cpp`,
  `cpp/lib/datalink/tests/test_usart_divider.cpp`
- Modify: `docs/architecture/components/datalink.md` (The transports)

**Interfaces:**

- Produces:
  - `class ByteRing` (`quadrille::datalink`), over a buffer of its owner:
    `explicit ByteRing(std::span<std::uint8_t> buffer)`;
    `[[nodiscard]] bool push(std::span<const std::uint8_t> bytes)`, all or
    nothing; `[[nodiscard]] std::span<const std::uint8_t> oldest() const`,
    the oldest bytes held, up to the end of the buffer;
    `void consume(std::size_t count)`; `[[nodiscard]] std::size_t size() const`;
    `[[nodiscard]] std::size_t room() const`. Pure logic, no lock: its
    owner guards it.
  - `namespace quadrille::datalink::ring`, the bytes from `from` up to
    `to`, in order, `second` empty unless they wrap:

    ```cpp
    struct Pieces
    {
        std::span<const std::uint8_t> first;
        std::span<const std::uint8_t> second;
    };
    [[nodiscard]] Pieces received(std::span<const std::uint8_t> ring,
                                  std::size_t from,
                                  std::size_t to);
    ```

  - `namespace quadrille::datalink::usart`:
    `[[nodiscard]] std::uint32_t divider(std::uint32_t clockHz, std::uint32_t baud)`,
    the value of BRR for an oversampling by 16, rounded to the nearest;
    `[[nodiscard]] std::uint32_t actualBaud(std::uint32_t clockHz, std::uint32_t divider)`.
  - `TransportCounters::lostBytes` (the times bytes were lost before the
    decoder: a FIFO or a ring full, an overrun) and
    `TransportCounters::lineErrors` (framing, noise, parity), both
    `std::uint32_t{}`.

- [ ] **Step 1: Write the failing tests**

```cpp
TEST(ByteRing, PushesAndConsumesInOrder)
TEST(ByteRing, WrapsInTwoRuns)
// buffer of 8; push 6, consume 6; push 5: oldest() is 2 bytes (to the end),
// consume 2, oldest() is the 3 others; their bytes are those pushed.
TEST(ByteRing, RefusesWholeWhenNoRoom)
// buffer of 8, push 6: push of 3 is false, size() still 6, room() 2.

TEST(RingRead, InOrderWithoutWrap)          // from 2 to 7 of 16: first is [2,7), second empty
TEST(RingRead, WrapsTheEndOfTheRing)        // from 12 to 3 of 16: first [12,16), second [0,3)
TEST(RingRead, NothingWhenFromEqualsTo)

TEST(UsartDivider, AtTheClockOfApb2)
// clock 84'000'000:
EXPECT_EQ(usart::divider(84'000'000, 921'600), 0x5BU);     // 923077 baud
EXPECT_EQ(usart::actualBaud(84'000'000, 0x5BU), 923'076U);
EXPECT_EQ(usart::divider(84'000'000, 2'000'000), 0x2AU);   // exact
EXPECT_EQ(usart::divider(84'000'000, 1'000'000), 0x54U);   // exact
EXPECT_EQ(usart::divider(84'000'000, 4'000'000), 0x15U);   // exact
```

- [ ] **Step 2:** Run `-R 'ByteRing|RingRead|UsartDivider'`. Expected:
  fail to build.
- [ ] **Step 3:** Write the three pieces and the two counts. A divider is
  `clockHz / baud` rounded: with oversampling by 16, BRR is 16 times
  USARTDIV, mantissa and fraction together.
- [ ] **Step 4:** Run them, then every unit test. Expected: pass.
- [ ] **Step 5:** In [The transports](../../architecture/components/datalink.md#the-transports),
  a UART also counts the bytes it lost before its decoder and the errors
  of its line; a link that has none counts 0.
- [ ] **Step 6:** Lint, commit `feat(datalink): add the rings, the divider and the counts of a UART`.

## Task 4: The flight controller board at 168 MHz

**Files:**

- Modify: `cpp/node/stm32f405/startup.cpp`
- Modify: `docs/hardware/hardware.md` (Flight controller board)

**Interfaces:**

- Produces: `SystemCoreClock` = 168'000'000 once the reset handler set
  the clocks; APB1 42 MHz, APB2 84 MHz, PLLQ 48 MHz.

- [ ] **Step 1:** In `Reset_Handler()`, after the copy of the data and
  the bss, and before `__libc_init_array()`, which makes the static
  objects, set the clocks of [Global Constraints](#global-constraints)
  with the LL of RCC, FLASH and PWR: HSE on, waited for a bounded time;
  flash latency, prefetch and caches before the switch; the PLL; AHB,
  APB1, APB2; SYSCLK to the PLL, waited for. An HSE or a PLL that does not
  come stops the board in an endless loop of its own function, where a
  debugger shows it. Then `SystemCoreClock` = 168 MHz.
- [ ] **Step 2:** Build `stm32f405`. Expected: no warning.
- [ ] **Step 3: On the board.** Flash and run `time-board-check` and
  `datalink-board-check` as their `check.gdb` say
  (`cpp/lib/time/tests/stm32f405/check.gdb`,
  `cpp/lib/datalink/tests/stm32f405/check.gdb`). Expected: every value
  as written in each `check.gdb`. Report the values printed.
- [ ] **Step 4:** In [Flight controller board](../../hardware/hardware.md#flight-controller-board),
  the crystal of 8 MHz and the clocks it gives each bus, with the startup
  as where they are set.
- [ ] **Step 5:** Lint, commit `feat(node): run the flight controller board at 168 MHz from its crystal`.

## Task 5: `Usart1Link`

**Files:**

- Create: `cpp/lib/datalink/include/datalink/stm32f405/usart1_link.hpp`,
  `cpp/lib/datalink/src/stm32f405/usart1_link.cpp`
- Modify: `cpp/lib/datalink/src/stm32f405/freertos_datalink_driver.cpp`
  (`TASK_PRIORITY` to `configMAX_PRIORITIES - 3U`)
- Modify: `cpp/lib/datalink/CMakeLists.txt` (`quadrille-datalink-stm32f405`
  gains the source, and `stm32f405-device`)
- Modify: `docs/architecture/components/datalink.md` (Variants),
  `docs/hardware/hardware.md` (Wiring)

**Interfaces:**

- Consumes: `ByteRing`, `ring::received()`, `usart::divider()`,
  `TransportCounters` (Task 3); `FramingDecoder`, `encodeStreamFrame()`.
- Produces: `class Usart1Link final : public AbsLink`
  (`quadrille::datalink`): `explicit Usart1Link(std::uint32_t baud)`;
  the `AbsLink` methods; `fixedNeighbour()` returns `Neighbour{0}`;
  `[[nodiscard]] std::uint32_t minimumFreeStackWords() const` of its
  receive task, 0 when not made. One instance per program: a second
  `start()` while one is started answers `NO_CONTEXT`.

- [ ] **Step 1:** Write `Usart1Link` as
  [The UART link of the flight controller board](../specs/2026-12-09-datalink-uart-links-design.md#the-uart-link-of-the-flight-controller-board)
  says: DMA2 stream 2 channel 4 circular for the receive ring, its half
  and complete transfer and the idle line of USART1 notifying the receive
  task from the interrupt; DMA2 stream 7 channel 4 for the send ring, its
  complete transfer starting the next run of `oldest()`; the error flags
  (ORE, FE, NE) cleared and counted in `lostBytes` (ORE) and `lineErrors`
  (FE, NE); the interrupts at `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`;
  the handlers `USART1_IRQHandler`, `DMA2_Stream2_IRQHandler`,
  `DMA2_Stream7_IRQHandler` in its source, through a pointer to the
  instance, as `TIM5_IRQHandler` does. The divider reads the frequency of
  APB2 from RCC and `SystemCoreClock`. `send()` pushes the frame and
  starts the DMA in a critical section; a frame with no room is
  `FAILED`. The receive task at `configMAX_PRIORITIES - 2U`. `stop()`
  returns once no call of the listener runs, as `FreeRtosDatalinkDriver`
  waits for its own.
- [ ] **Step 2:** Move the task of `FreeRtosDatalinkDriver` to
  `configMAX_PRIORITIES - 3U`; its comment says it stays below the
  receive task of the links and the clocks.
- [ ] **Step 3:** Build `stm32f405`, then `linux` and every unit test.
  Expected: no warning, all pass.
- [ ] **Step 4:** In [Variants](../../architecture/components/datalink.md#variants),
  `Usart1Link` in the table, the TBD of the UART link of the board
  removed, the priority of the task of `datalink` below the receive task
  of the links. In [Links](../../architecture/components/datalink.md#links),
  the row of the `flight-controller` board and the `gateway`: UART, 8N1,
  its baud rate given by the program, its TBD removed. In
  [Wiring](../../hardware/hardware.md#wiring), the Wi-Fi module on
  `uart1`, its TBD removed; the pins and the crossing of the two UARTs,
  the grounds joined.
- [ ] **Step 5:** Lint, commit `feat(datalink): add the UART link of the flight controller board`.

## Task 6: `EspUartLink`

**Files:**

- Create: `cpp/lib/datalink/include/datalink/esp32c3/esp_uart_link.hpp`,
  `cpp/lib/datalink/src/esp32c3/esp_uart_link.cpp`
- Modify: `cpp/lib/datalink/src/esp32c3/esp_datalink_driver.cpp`
  (`TASK_PRIORITY` to `configMAX_PRIORITIES - 5U`)
- Modify: `cpp/lib/datalink/CMakeLists.txt` (`quadrille-datalink-esp32c3`
  gains the source and `idf::esp_driver_uart`)
- Modify: `cpp/node/esp32c3/node.cmake` (`esp_driver_uart` in
  `COMPONENTS`)
- Modify: `docs/architecture/components/datalink.md` (Variants),
  `docs/process/build.md` if it names the components

**Interfaces:**

- Consumes: `TransportCounters` (Task 3); `FramingDecoder`,
  `encodeStreamFrame()`.
- Produces: `class EspUartLink final : public AbsLink`:
  `explicit EspUartLink(std::uint32_t baud)`; the `AbsLink` methods;
  `fixedNeighbour()` returns `Neighbour{0}`;
  `[[nodiscard]] std::uint32_t minimumFreeStackBytes() const` of its
  receive task.

- [ ] **Step 1:** Write `EspUartLink` as
  [The UART link of the Wi-Fi module](../specs/2026-12-09-datalink-uart-links-design.md#the-uart-link-of-the-wi-fi-module)
  says: `uart_param_config()`, `uart_set_pin(UART_NUM_1, 4, 3, ...)`,
  `uart_driver_install()` with a receive ring, a send ring of at least the
  window, and a queue of events, in `start()`; the receive FIFO threshold
  and timeout set for 2 Mbaud; a static receive task at
  `configMAX_PRIORITIES - 4U` waiting on the events: `UART_DATA` read and
  decoded, `UART_FIFO_OVF` and `UART_BUFFER_FULL` counted in `lostBytes`
  and the input flushed, `UART_FRAME_ERR` and `UART_PARITY_ERR` in
  `lineErrors`. `send()` frames the block, asks
  `uart_get_tx_buffer_free_size()`, refuses it with no room, else
  `uart_write_bytes()`, which then does not wait.
- [ ] **Step 2:** Move the task of `EspDatalinkDriver` to
  `configMAX_PRIORITIES - 5U`, its comment as in Task 5.
- [ ] **Step 3:** Build `esp32c3`, then `esp32c3-board-check`. Expected:
  no warning.
- [ ] **Step 4:** In [Variants](../../architecture/components/datalink.md#variants),
  `EspUartLink` in the table, the TBD of the UART of the module removed.
- [ ] **Step 5:** Lint, commit `feat(datalink): add the UART link of the Wi-Fi module`.

## Task 7: `LinkSpeedTest`

**Files:**

- Modify: `cpp/lib/datalink/tests/proto/test_messages.proto`,
  `test_messages.options`, `cpp/config/message-ids.txt`
- Create: `cpp/lib/datalink/tests/speed_test_settings.hpp`
- Create: `cpp/lib/datalink/tests/speed_math.hpp`
- Create: `cpp/lib/datalink/tests/link_speed_test.hpp`
- Test: `cpp/lib/datalink/tests/test_link_speed_test.cpp`, in
  `datalink-tests`

**Interfaces:**

- Consumes: `ReliableSenderBase::held()` (Task 2);
  `TransportCounters::lostBytes`, `lineErrors` (Task 3).
- Produces:
  - `message TestSpeed { uint32 number = 1; bytes filler = 2; }`, msgid
    105, `filler` max_size 183, so that it encodes to
    `RELIABLE_PAYLOAD_SIZE` filled: a `static_assert` checks
    `datalink_test_TestSpeed_size == RELIABLE_PAYLOAD_SIZE`.
  - `speed_test_settings.hpp`: `constexpr std::uint32_t SPEED_TEST_BAUD = 921'600;`,
    `constexpr bool FLIGHT_CONTROLLER_SENDS = true;`,
    `constexpr bool GATEWAY_SENDS = true;`,
    `[[nodiscard]] constexpr bool SpeedTestSends(NodeType type)`.
  - `speed_math.hpp`, `namespace quadrille::datalink::speed`:
    `[[nodiscard]] std::uint32_t bytesPerSecond(std::uint64_t bytes, std::uint32_t milliseconds)`
    (0 for 0 ms); `[[nodiscard]] std::uint32_t theoretical(std::uint32_t baud, std::size_t frameBytes)`,
    `baud / 10 * RELIABLE_PAYLOAD_SIZE / frameBytes`;
    `[[nodiscard]] std::uint32_t shareTenths(std::uint32_t measured, std::uint32_t theoretical)`,
    the share in tenths of a percent;
    `[[nodiscard]] std::size_t recordFrameBytes(NodeId source, std::uint32_t start, NodeId destination)`,
    the bytes on the line of a `DATA` carrying a full `TestSpeed` record
    numbered `RECORDS`, from `source` to `destination`, encoded through
    the codecs of `datalink` (record, envelope to a node, header of a
    `DATA`, `encodeStreamFrame()`): the test gives it the real
    identities, which change the size of the envelope.
  - In `link_speed_test.hpp`, `peerWaitMs` 0 waiting for ever, `run()`
    called once:

    ```cpp
    struct LinkSpeedTestOptions
    {
        NodeIdentity self;
        NodeType peer;
        bool sends;
        bool peerSends;
        std::uint32_t baud;
        std::uint32_t peerWaitMs;
    };
    struct LinkSpeedTestResult
    {
        bool peerMet;
        bool passed;
        std::uint32_t taken;
        std::uint32_t refusedFull;
        std::uint32_t received;
        std::uint32_t duplicates;
        std::uint32_t sendMs;
        std::uint32_t receiveMs;
    };
    class LinkSpeedTest
    {
      public:
        static constexpr std::uint32_t RECORDS = 2000;
        static constexpr std::size_t SLOTS = RELIABLE_WINDOW;
        static constexpr std::uint32_t IDLE_END_MS = 5000;
        static constexpr std::uint32_t RUN_BOUND_MS = 120'000;
        static constexpr std::uint32_t WAIT_LINE_MS = 2000;
        LinkSpeedTest(time::TimeManager &time,
                      diag::DiagManager &diag,
                      AbsDatalinkDriver &driver,
                      AbsLink &link,
                      LinkSpeedTestOptions options);
        [[nodiscard]] LinkSpeedTestResult run(void (*sleep)(std::uint32_t milliseconds));
        void stop();
    };
    ```

- [ ] **Step 1: Write the failing tests**

```cpp
TEST(SpeedMath, TheoreticalAt921600)
// frameBytes = recordFrameBytes(UINT64_MAX, UINT32_MAX, UINT64_MAX - 1),
// between 230 and STREAM_FRAME_SIZE;
// theoretical(921'600, frameBytes) between 68'000 and 77'000.
TEST(SpeedMath, NoOverflowAtTheBounds)
EXPECT_EQ(speed::bytesPerSecond(2000ULL * 192, 1), 384'000'000U);
EXPECT_EQ(speed::bytesPerSecond(2000ULL * 192, 120'000), 3'200U);
EXPECT_EQ(speed::shareTenths(70'000, 70'000), 1000U);
EXPECT_EQ(speed::shareTenths(4'000'000'000U, 70'000), /* no wrap */ 57'142'857U);

// Two nodes over a pair of MemoryLink framed, one frame in ten damaged on
// each end, each in a ThreadDatalinkDriver, short waits (peerWaitMs 5000):
TEST(LinkSpeedTest, BothWays)
// both results: peerMet, passed; received == RECORDS; duplicates == 0;
// taken == RECORDS.
TEST(LinkSpeedTest, OneWay)
// flight controller sends, gateway does not: both passed; the gateway
// received == RECORDS; each run returns well before RUN_BOUND_MS.
TEST(LinkSpeedTest, EndsWithNoPeer)
// one node alone, peerWaitMs 200: peerMet false, passed false, returns.
```

- [ ] **Step 2:** Run `-R 'SpeedMath|LinkSpeedTest'`. Expected: fail to
  build.
- [ ] **Step 3:** Add `TestSpeed` and its id to the registry.
- [ ] **Step 4:** Write `speed_math.hpp`, `speed_test_settings.hpp` and
  `LinkSpeedTest` as
  [The speed test](../specs/2026-12-09-datalink-uart-links-design.md#the-speed-test)
  says, in the manner of `board_scenario.hpp`: no GoogleTest, no
  allocation. One manager, one link timed by `UART_TIMING`, its buffers
  for one neighbour and a received queue of
  `2 * MAX_IN_FLIGHT_PER_NEIGHBOUR`; a `NodeWatch` of the peer type; a
  `OneOfTypeSender<datalink_test_TestSpeed>` of `SLOTS`; a
  `ReliableReceiver` marking each number in a bitmap of `RECORDS`. Sends
  as fast as the sender takes them, a refused send tried again after
  1 ms and counted. The end, the bound and the result are those of the
  spec. The report is logged through a logger `speed-test` of the diag
  given, one fact per line, integers only: the settings; what it sent
  (taken, refused full, `sendMs`, bytes per second); what it received
  (taken once, taken again, missing out of `RECORDS` when the peer sends,
  `receiveMs`, bytes per second, share of the theoretical in tenths of a
  percent); the theoretical and the bytes of a frame; the counters of the
  manager for its link, and of the sender and the receiver; a last line
  `speed test: done` or `speed test: no peer`.
- [ ] **Step 5:** Run them, then every unit test, and
  `lint-message-ids.sh`. Expected: pass.
- [ ] **Step 6:** Lint, commit `test(datalink): add the speed test of a link`.

## Task 8: The test programs of the boards

**Files:**

- Create: `cpp/lib/datalink/tests/esp32c3/uart_speed_check.cpp`;
  modify `cpp/lib/datalink/tests/esp32c3/datalink_check.hpp`
- Modify: `cpp/check/esp32c3/main.cpp`
- Create: `cpp/lib/datalink/tests/stm32f405/uart_speed_check.hpp`,
  `cpp/lib/datalink/tests/stm32f405/uart_speed_check.cpp`
- Create: `cpp/check/stm32f405/CMakeLists.txt`,
  `cpp/check/stm32f405/main.cpp`
- Modify: `cpp/lib/datalink/CMakeLists.txt`, `cpp/CMakeLists.txt`
- Modify: `docs/process/build.md` (Targets, Commands),
  `docs/process/tests.md` (Levels, Manual tests),
  `docs/architecture/components/datalink.md` (Variants: the speed test)

**Interfaces:**

- Consumes: `Usart1Link` (Task 5), `EspUartLink` (Task 6),
  `LinkSpeedTest`, `SpeedTestSends()`, `SPEED_TEST_BAUD` (Task 7).
- Produces:
  - module: `bool runUartSpeedTest();` in `datalink_check.hpp`, in the
    library `datalink-esp32c3-check`;
  - board: `bool runUartSpeedTest(time::TimeManager &time, diag::DiagManager &diag);`
    in `uart_speed_check.hpp`, in a new library `datalink-stm32f405-check`
    (`quadrille-datalink-stm32f405`, `stm32f405-device`, the test
    messages);
  - the program `stm32f405-board-check`, built by the `stm32f405` preset
    with every target.

- [ ] **Step 1: The module.** `runUartSpeedTest()` makes an `EspUartLink`
  of `SPEED_TEST_BAUD`, an `EspDatalinkDriver` and a `LinkSpeedTest`:
  type `GATEWAY`, peer `FLIGHT_CONTROLLER`, `sends` and `peerSends` from
  `SpeedTestSends()`, `peerWaitMs` 60'000, identity and start number from
  `esp_random()`. It runs in a static task, as the check of `datalink`
  does, and prints with `printf()` the least stack left by the task of
  `datalink` and the receive task, then returns the result. Its time and
  diag: those of the check of `datalink` if they can be shared, else its
  own. `main.cpp` runs `time`, `datalink`, then the speed test, and
  prints `PASSED` only when the three passed.
- [ ] **Step 2: The board.** `runUartSpeedTest(time, diag)` makes a
  `Usart1Link` of `SPEED_TEST_BAUD`, a `FreeRtosDatalinkDriver` and a
  `LinkSpeedTest`: type `FLIGHT_CONTROLLER`, peer `GATEWAY`, `peerWaitMs`
  0; identity and start number from the RNG of the STM32 (its clock on,
  RNGEN, each word read once DRDY). It logs the least stack left by the
  task of `datalink` and the receive task, and returns the result. The
  objects are static, made before the scheduler starts.
- [ ] **Step 3: The program of the board.** `cpp/check/stm32f405/main.cpp`
  makes the time and the diag of the board as
  `app/flight-controller/board/main.cpp` does, starts them, makes a
  static task below the receive task of the link that calls
  `runUartSpeedTest()` then logs `board check: PASSED` or
  `board check: FAILED`, and starts the scheduler. `cpp/CMakeLists.txt`
  adds `check/stm32f405` on the `stm32f405` node.
- [ ] **Step 4:** Build `linux` and every unit test, `stm32f405`,
  `esp32c3`, `esp32c3-board-check`. Every lint script. Expected: all pass,
  no warning.
- [ ] **Step 5: Docs.** [build](../../process/build.md): the target
  `stm32f405-board-check`, the test program of the board, beside the
  checks read with a debugger. [tests](../../process/tests.md): the test
  between the two boards at the level of the board checks, and its manual
  test: the wiring, the two programs flashed, `scripts/logs.sh` on each
  board, the header of the settings for the way and the baud rate.
  [datalink](../../architecture/components/datalink.md): the speed test
  next to the board scenario, in a few lines, pointing at its header.
- [ ] **Step 6:** Commit `test(datalink): run the speed test between the two boards`.

## Task 9: The runs on the boards

Run by the controller, not by an implementer: its results go to the
owner.

- [ ] **Step 1:** Flash `stm32f405-board-check` and `esp32c3-board-check`.
  Read both terminals: `scripts/logs.sh stm32f405`, and the USB serial
  port of the module, reset after the reader is open.
- [ ] **Step 2:** At 921600 baud, the three settings: both ways, the
  board alone sending, the module alone sending; each a build and a flash
  of both boards. Keep each report.
- [ ] **Step 3:** At 2 Mbaud, both ways.
- [ ] **Step 4:** Give the owner a table: setting, received out of
  `RECORDS`, taken again, throughput, share of the theoretical, the
  counters that are not zero. Settings back to 921600, both ways, before
  the branch is handed back.
