# Design: the UART links of datalink, and their speed test between the boards <!-- omit from toc -->

Read by: whoever plans or builds the UART links of `datalink` and their
test between the flight controller board and the Wi-Fi module, and the
owner who approves it.
Changed: while this step is designed, after the owner's approval. A work
document: the lasting design goes to the docs of
[Docs to update](#docs-to-update).

## Table of contents <!-- omit from toc -->

- [Intent](#intent)
- [Goals, non-goals, anti-goals](#goals-non-goals-anti-goals)
- [Constraints](#constraints)
- [Approaches](#approaches)
- [What changes, in short](#what-changes-in-short)
- [The clock of the flight controller board](#the-clock-of-the-flight-controller-board)
- [The UART link of the flight controller board](#the-uart-link-of-the-flight-controller-board)
- [The UART link of the Wi-Fi module](#the-uart-link-of-the-wi-fi-module)
- [The receive tasks](#the-receive-tasks)
- [What a UART counts](#what-a-uart-counts)
- [The times of a UART](#the-times-of-a-uart)
- [The speed test](#the-speed-test)
- [The theoretical throughput](#the-theoretical-throughput)
- [The test programs of the boards](#the-test-programs-of-the-boards)
- [Running the test](#running-the-test)
- [Risks](#risks)
- [Tests](#tests)
- [Docs to update](#docs-to-update)
- [Left to the builder](#left-to-the-builder)
- [Calls made without the owner](#calls-made-without-the-owner)

## Intent

The core of `datalink` is built on `feat/datalink-v2`: the layers, the
reliable delivery, the framing of a byte stream (COBS and a CRC16) and
the times of a link layer over a UART, `UART_TIMING`
([datalink](../../architecture/components/datalink.md)). No UART link
exists: the link between the `flight-controller` board and the `gateway`
is still TBD
([Links](../../architecture/components/datalink.md#links)).

The owner wants, tonight:

- **A UART link on each board**: the flight controller board (STM32F405)
  and the Wi-Fi module (ESP32-C3), joined by a UART.
- **An integration test between the two boards** that validates the
  communication brick: what it should give, known beforehand, against
  what it gives. The test is a speed test. It measures the most the
  brick carries, and shows it as a share of the theoretical throughput of
  the line: close is fine, far means looking for why. Above all, every
  message arrives once, with no loss and no duplicate.
- **The owner judges** from the reports, on each board, what is fine and
  what is not: the test prints what it measured, it does not grade the
  throughput.
- **Then raise the baud rate**, to 2 Mbaud perhaps, to see whether it
  holds or whether the errors explode.

## Goals, non-goals, anti-goals

Goals:

- A UART link on the flight controller board: USART1, sent and received
  by DMA.
- A UART link on the Wi-Fi module: UART1, through the UART driver of
  ESP-IDF.
- The baud rate a parameter of each link: 921600 to start, 2 Mbaud to
  try.
- The flight controller board at 168 MHz from its crystal, for every
  program of the board.
- A speed test, given by `datalink` in its tests, run by the test program
  of the Wi-Fi module that exists and by a new test program of the flight
  controller board, each printing its report on its own terminal.

Non-goals:

- The programs of the boards, `flight-controller-board` and `gateway`,
  starting `datalink`: their identity, their start number and their
  links stay TBD
  ([Nodes](../../architecture/components/datalink.md#nodes)).
- The Wi-Fi and the UDP link of the `gateway`.
- A grade of the throughput, and a sweep of the baud rates by the test
  itself: a baud rate is changed by hand, and both boards flashed again.
- The test in the CI, which has no board.

Anti-goals, what would make it a failure even if it runs:

- A test that loses messages by design when it sends at the most: it
  would hide a real loss among the expected ones.
- The checks that run today on one board, in memory, changed in what they
  prove.
- A link whose `send()` waits for the line, or that calls `datalink` from
  an interrupt.

## Constraints

- **The contract of a link**
  ([abs_link.hpp](../../../cpp/lib/datalink/include/datalink/services/abs_link.hpp)):
  `onFrame()` gives only whole, intact blocks; `send()` never waits, is
  never called from an interrupt, and a block it refuses is as one lost,
  sent again after `ackTimeout`. The listener takes the lock of the
  driver (`DatalinkManager::receive()`): it is never called from an
  interrupt either.
- **The wiring**, given by the owner. 8N1, no flow control, crossed, the
  grounds joined:

  |            | Flight controller board | Wi-Fi module |
  | ---------- | ----------------------- | ------------ |
  | Peripheral | USART1                  | `UART_NUM_1` |
  | TX         | PB6 (AF7)               | GPIO4        |
  | RX         | PB7 (AF7)               | GPIO3        |

  PB6 goes to GPIO3, GPIO4 to PB7. On the board, PB6 and PB7 are the
  connector `uart1`
  ([schematic](../../../libs/drone-fc2-hw/flight-controller/Docs/Flight_Controller_Schematic.md)).
- **The drivers of the STM32**: CMSIS and the headers of the LL, no HAL
  ([ADR-0003](../../decisions/0003-cmsis-and-ll-drivers-on-the-stm32.md)).
  A driver lives in a component; the node folder only boots
  ([CPP-9](../../../rules/coding-rules/cpp.md#cpp-9-a-node-folder-builds-and-boots-only)).
  No `#if` per node
  ([CPP-10](../../../rules/coding-rules/cpp.md#cpp-10-no-preprocessor-condition-on-a-node-or-a-variant)),
  no allocation once started
  ([CPP-7](../../../rules/coding-rules/cpp.md#cpp-7-no-dynamic-allocation-on-a-board-once-started)).
- **The memory of the STM32**: the CCM RAM is not used
  ([stm32f405.ld](../../../cpp/node/stm32f405/stm32f405.ld)), so every
  buffer is in SRAM, which the DMA reaches.
- **The Wi-Fi module** logs on its USB serial port: `UART_NUM_1` is free.
  ESP-IDF is v6.1.1; its UART driver is the component `esp_driver_uart`,
  not yet in the components of
  [node.cmake](../../../cpp/node/esp32c3/node.cmake).
- **ESP-IDF makes one program per build**: the test program of the module
  is built by a second configure of `cpp/`, out of the build of every
  target ([build](../../process/build.md#commands)).

## Approaches

Where the test lives and runs:

- **A. Two new programs, each with its own report.** A test program per
  board; each judges what it receives and prints it on its terminal.
- **B. Two new programs, the whole report on the Wi-Fi module.** As A,
  then the flight controller board sends its results over the link under
  test, and the module prints both sides. Refused by the owner.
- **C. The speed test added to the checks that exist.** No new build of
  ESP-IDF, but the check of one board, in memory today, would need the
  other board.

The owner chose a mix of A and C: `datalink` gives the speed test in its
tests, as it gives `board_scenario.hpp`; the test program of the Wi-Fi
module that exists, `esp32c3-board-check`, runs it after the other
checks, which are commented out by hand when not wanted; a new test
program of the flight controller board runs it too. Each board prints its
own report: on the USB serial port for the module, over RTT through the
J-Link for the board.

What the test sends through:

- **`send()`, direct.** A message sent while the window of its first hop
  is full is dropped at its own node, and `send()` answers `OK`
  ([Risks](../../architecture/components/datalink.md#risks)): a component
  does not see the room of the window. At the most, the test would lose
  messages with no fault of the link.
- **The reliable delivery.** It sends only into the room of the window,
  and keeps each record until it is acknowledged: at the most, nothing is
  lost by design. It is also what the logs, then the telemetry, use. It
  costs a record of 192 bytes in a payload of 224.

The owner doubted the reliable delivery, then accepted it: the test sends
through it.

## What changes, in short

| Piece                                | Where                                         | Change                                                                                             |
| ------------------------------------ | --------------------------------------------- | -------------------------------------------------------------------------------------------------- |
| The clock of the board               | `cpp/node/stm32f405/startup.cpp`              | 168 MHz from the HSE, before the static objects and `main()`.                                      |
| `Usart1Link`                         | `quadrille-datalink-stm32f405`                | New: the UART link of the flight controller board.                                                 |
| `EspUartLink`                        | `quadrille-datalink-esp32c3`                  | New: the UART link of the Wi-Fi module.                                                            |
| `TransportCounters`                  | `datalink/models/transport_counters.hpp`      | Two counts more, zero on UDP and in memory ([What a UART counts](#what-a-uart-counts)).            |
| `ReliableSenderBase`                 | `datalink/services/reliable_sender_base.hpp`  | `held()`: the records its streams still hold ([The speed test](#the-speed-test)).                  |
| `UART_TIMING`                        | `datalink/constants/link_timings.hpp`         | `ackTimeout` 150 ms, `neighbourLostAfter` 800 ms ([The times of a UART](#the-times-of-a-uart)).    |
| The task of `datalink` on each board | `FreeRtosDatalinkDriver`, `EspDatalinkDriver` | One priority lower, below the receive task of the links ([The receive tasks](#the-receive-tasks)). |
| `esp_driver_uart`                    | `cpp/node/esp32c3/node.cmake`                 | Added to the components of ESP-IDF.                                                                |
| `LinkSpeedTest`, `TestSpeed`         | `cpp/lib/datalink/tests/`                     | New: the speed test, and its message, id 105.                                                      |
| `datalink-esp32c3-check`             | `cpp/lib/datalink/tests/esp32c3/`             | Gains the speed test over `EspUartLink`.                                                           |
| `datalink-stm32f405-check`           | `cpp/lib/datalink/tests/stm32f405/`           | New: the speed test over `Usart1Link`.                                                             |
| `esp32c3-board-check`                | `cpp/check/esp32c3/main.cpp`                  | Runs the speed test after the other checks.                                                        |
| `stm32f405-board-check`              | `cpp/check/stm32f405/`                        | New: the test program of the flight controller board.                                              |

## The clock of the flight controller board

The board runs today on its internal oscillator, HSI, at 16 MHz, with no
PLL ([startup.cpp](../../../cpp/node/stm32f405/startup.cpp)). At 16 MHz,
921600 baud comes out at 941176, +2.1 %, plus the drift of the HSI: at
the edge of what a UART tolerates. The owner gives the configuration of
another software of the same board:

- the HSE, the crystal of 8 MHz, into the main PLL: M = 4, so 2 MHz in;
  N = 168, so 336 MHz for the VCO; P = 2, so 168 MHz for SYSCLK; Q = 7,
  so 48 MHz for USB, SDIO and the RNG;
- AHB /1, 168 MHz; APB1 /4, 42 MHz, its timers at 84 MHz; APB2 /2,
  84 MHz, the clock of USART1, its timers at 168 MHz;
- the flash at 5 wait states, prefetch and the instruction and data
  caches on, set before SYSCLK moves to the PLL;
- the regulator on scale 1, as at reset.

The reset handler sets it before the static objects are made and
`main()` runs, and sets `SystemCoreClock` to 168 MHz: every program of
the board runs at 168 MHz, and every object sees it. FreeRTOS reads
`SystemCoreClock` when its scheduler starts; `Tim5Counter` reads the
prescaler of APB1, and finds its 84 MHz. The board checks of `time` and
of `datalink` run again on the board.

An HSE that does not start, within a bounded wait, stops the board in an
endless loop, as a failed assertion does: on the bench the debugger
shows where.

## The UART link of the flight controller board

`Usart1Link`, in `quadrille-datalink-stm32f405`
(`datalink/stm32f405/usart1_link.hpp`). One instance: it owns USART1,
DMA2 stream 2 and stream 7, and their interrupt handlers, as
`Tim5Counter` owns TIM5.

- **Setup**: PB6 and PB7 in AF7; the clocks of GPIOB, USART1 and DMA2;
  8N1, no flow control, oversampling by 16; the divider computed from the
  frequency of APB2, read from RCC, and the baud rate of the constructor.
  At 84 MHz, 921600 gives 923077 (+0.16 %); 1, 2 and 4 Mbaud are exact.
- **Receiving**: DMA2 stream 2, channel 4, circular, into a ring in SRAM.
  The half transfer and the transfer complete of the stream, and the
  idle line of USART1, each notify a receive task of the link, from the
  interrupt. The task reads the ring from where it stopped up to the
  position of the DMA, gives the bytes to a `FramingDecoder`, and each
  block to the listener. The interrupts only notify: the listener takes
  a lock. While the bytes come without a pause, the idle line never
  fires: the task gets them at each half of the ring, so the size of the
  ring adds to the round trip of a frame, and is chosen with it.
- **The receive task**: a static FreeRTOS task of the link, made by
  `start()` ([The receive tasks](#the-receive-tasks)).
- **Sending**: DMA2 stream 7, channel 4. `send()` frames the block
  (`encodeStreamFrame()`) into a ring of the link, and starts the DMA on
  the bytes queued when it is idle; its transfer complete starts the next
  run of bytes. A frame with no room in the ring is refused
  (`SendResult::FAILED`). The ring holds the whole window of the
  neighbour, `MAX_IN_FLIGHT_PER_NEIGHBOUR` frames of
  `STREAM_FRAME_SIZE`, and room for the small frames: the transport never
  refuses a frame the window took.
- **The interrupts** are at
  `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` or below, as TIM5, since
  they call FreeRTOS.
- **The errors of the line**: an overrun, a framing error or a noise
  flag of USART1 is cleared and counted
  ([What a UART counts](#what-a-uart-counts)).
- **`fixedNeighbour()`** gives the one neighbour of a UART, so that each
  end greets the other; **`stop()`** stops the DMA and the interrupts and
  returns once no call of the listener runs. The link is never
  destroyed.

## The UART link of the Wi-Fi module

`EspUartLink`, in `quadrille-datalink-esp32c3`
(`datalink/esp32c3/esp_uart_link.hpp`), over the UART driver of ESP-IDF.

- **Setup**: `UART_NUM_1`, TX on GPIO4, RX on GPIO3, 8N1, no flow
  control, the baud rate of the constructor. `start()` installs the
  driver, with its receive and send rings and its queue of events:
  ESP-IDF allocates them there, at start-up.
- **Receiving**: a static task of the link waits on the queue of events
  of the driver, reads the bytes received, gives them to a
  `FramingDecoder`, and each block to the listener. The threshold of the
  receive FIFO and its timeout are set so that the FIFO of 128 bytes,
  full in 0.64 ms at 2 Mbaud, never overflows.
- **Sending**: `send()` frames the block, refuses it when the send ring
  of the driver has no room for it, else writes it, which then does not
  wait. The ring holds the whole window of the neighbour, as on the
  board.
- **The errors of the line**: an overflow of the FIFO or of the receive
  ring, a framing or a parity error, told by the events of the driver,
  are counted.
- `esp_driver_uart` is added to the components of
  [node.cmake](../../../cpp/node/esp32c3/node.cmake).

## The receive tasks

The receive task of a UART link empties a ring that the hardware fills:
late, it loses bytes. It runs above the task of `datalink` and below the
tasks of the clocks, so that it is never late behind the work of
`datalink`, and never delays a clock. No priority is free between them
today: the clocks are at `configMAX_PRIORITIES - 1` and `datalink` at
`- 2` on the board, at `- 3` and `- 4` on the module. So the task of
`datalink` moves one priority lower on each board, and the receive task
takes its place. The task of `datalink` stays below the clocks, as
[Variants](../../architecture/components/datalink.md#variants) wants.

The receive task gives each block to the manager, which takes the lock of
`datalink`: when the task of `datalink` holds it, the mutex of FreeRTOS
lends it the priority of the receive task until it releases it, still
below the clocks. The stack of each receive task is measured as the
other tasks, a quarter left free.

## What a UART counts

`TransportCounters` counts today what the decoder drops: COBS, CRC,
oversize. A UART also loses bytes before the decoder, which only shows
as a bad CRC. Two counts are added, zero on UDP and in memory:

- `lostBytes`: the times bytes were lost before the decoder: the receive
  FIFO or ring full, an overrun of the UART;
- `lineErrors`: the framing, noise and parity errors of the UART.

They are what shows whether a baud rate "holds", next to `droppedCrc`.

## The times of a UART

`UART_TIMING` was set before any UART existed. The reliable delivery
keeps the window of 16 frames full, and the send ring of the link holds
it: at 921600 baud, the last frame given to the link leaves about 40 ms
later, and its `ACK` comes back after about 45 ms one way, about 85 ms
both ways at once, where the `ACK` waits behind the frames of the other
way. With an `ackTimeout` of 50 ms, frames would be sent again for
nothing, then fail after their retries, and wait the `RELIABLE_RETRY` of
1 s.

The owner chose to raise the times rather than shrink the window:

| Value                | Before | After  | Why                                                                             |
| -------------------- | ------ | ------ | ------------------------------------------------------------------------------- |
| `ackTimeout`         | 50 ms  | 150 ms | Longer than a round trip with a full window queued on each way, at 921600 baud. |
| `neighbourLostAfter` | 300 ms | 800 ms | Longer than the life of a frame, 150 ms x 4, so that `isConsistent()` holds.    |
| `retries`            | 3      | 3      | Unchanged.                                                                      |
| `keepaliveAfter`     | 100 ms | 100 ms | Unchanged: several heartbeats before `neighbourLostAfter`.                      |
| `helloPeriod`        | 50 ms  | 50 ms  | Unchanged.                                                                      |

One way, the window covers the round trip and keeps the line full, so the
throughput measured is close to the theoretical; both ways at once, the
window of the link bounds each way below it. `RELIABLE_RETRY`, 1 s, stays above the
life of a frame on each hop, 600 ms on the UART. `UART_TIMING` also times
the board scenario, its checks on the boards and the unit tests that take
it: they run again, and a test that assumed 50 ms is fixed. The speed
test shows whether frames are still sent again for nothing: `duplicates`
of the link layer that receives.

## The speed test

`LinkSpeedTest`, in `cpp/lib/datalink/tests/`, as
[board_scenario.hpp](../../../cpp/lib/datalink/tests/board_scenario.hpp):
no GoogleTest, no allocation, the same code on both boards and on the
laptop. It runs one node of `datalink` over one link it is given, under
the time and the diag it is given.

What its program gives it:

- the time, the diag, the driver of `datalink` and the link of its board;
- the identity of its node, its type (`FLIGHT_CONTROLLER` on the board,
  `GATEWAY` on the module) and the type of its peer;
- a function that prints a line, on the terminal of the board.

The options of a run are in one header of the test, read by both
programs, so that the two ends never differ: **`SPEED_TEST_BAUD`**, the
baud rate, which each program also gives its link, and, for each board,
whether it **sends**: `FLIGHT_CONTROLLER_SENDS`, `GATEWAY_SENDS`. A node
knows its type, so it knows whether it sends, and whether its peer does:
a peer that sends and whose records never come is a loss, not a peer
that does not send. To try 2 Mbaud, or another way, the header changes
and both boards are flashed again.

The test knows its own records are acknowledged by a query added to the
reliable senders, `held()`: the records their streams still hold, read
under the lock, as `counters()` is. It is the only change of the test to
the core of `datalink`, with its unit test.

What it does:

1. It starts a manager with the link, timed by `UART_TIMING`, and waits
   for its peer to appear, printing a line every few seconds while it
   waits. On the Wi-Fi module, it waits at most `PEER_WAIT`, then prints
   that no peer came: the program of the module must end.
2. Once the peer appears, a node that sends sends `RECORDS` records of
   `TestSpeed` through a `OneOfTypeSender` to the type of its peer, as
   fast as the sender takes them: a send refused, the stream full, is
   tried again a moment later, and counted. Each record is full: its
   message carries its number and a filler, up to `RELIABLE_PAYLOAD_SIZE`.
3. Each node takes the records of its peer through `receiveReliable()`,
   marks each number in a bitmap, and counts those taken again.
4. It ends when its own records are all acknowledged, `held()` at zero,
   or it sends none, and it has taken `RECORDS` records, or its peer
   sends none, or nothing new came for `IDLE_END`. A bound on the whole
   run ends it in any case.
5. It prints its report.

The three settings, one way, the other way, both ways at once, are the
two `SENDS` of the header.

The report of each board:

- the settings: the baud rate, `send`, `RECORDS`;
- what it sent: the records taken by the sender, the sends refused full
  and tried again, the time from the first send to the last
  acknowledgement, the throughput seen by the sender;
- what it received: the records taken once, those taken again, those
  missing out of `RECORDS` when its peer sent, the time from the first
  record to the last, the throughput, and its share of the theoretical
  throughput;
- the theoretical throughput, and how it is made;
- the counters of the manager, of the link and of the sender and the
  receiver of the reliable delivery;
- the least stack left free by the task of `datalink` and the receive
  task of the link.

The test returns whether nothing was lost and nothing taken twice: every
record of its own acknowledged when it sends, `RECORDS` records taken
once when its peer sent, none taken again. The throughput is printed, not
graded. The program of the Wi-Fi module adds that result to its `PASSED`
or `FAILED`.

`TestSpeed` is a message of the tests, in
[test_messages.proto](../../../cpp/lib/datalink/tests/proto/test_messages.proto),
with the id 105 in the
[registry](../../../cpp/config/message-ids.txt).

## The theoretical throughput

One byte on the line is 10 bits in 8N1. A record carries 192 bytes of
the test. On the line it is a frame: the header of a `DATA`, the
envelope, the record, the CRC, COBS and the delimiter, about 252 bytes,
which the test takes from a record encoded, not from a constant.

The theoretical throughput is `baud / 10 x 192 / <bytes of the frame>`:
about 70 KB/s at 921600 baud, about 152 KB/s at 2 Mbaud. It counts the
frames of the records only. One way, the acknowledgements go on the other
wire and cost nothing; both ways at once, each wire also carries the
`ACK` of the other way, which waits behind the frames of that way: the
window of the link then bounds each way, and the throughput is expected
well below the one-way share.

## The test programs of the boards

Each component gives the check of each board as a library of its
`tests/`, and the test program of a board calls them; a check not wanted
is commented out by hand in the program, and the program is committed
with every check on.

- **The Wi-Fi module**: `datalink-esp32c3-check` gains the speed test
  over `EspUartLink`, with its `EspDatalinkDriver`. Its identity and its
  start number come from `esp_random()`. The program,
  [main.cpp](../../../cpp/check/esp32c3/main.cpp), runs the check of
  `time`, then the check of `datalink` in memory, then the speed test,
  and prints `PASSED` or `FAILED`. It prints with `printf()` on the USB
  serial port, as the other checks. Run with every check on, it needs
  the flight controller board running its test program, or the speed
  test prints that no peer came.
- **The flight controller board**: a new library
  `datalink-stm32f405-check` gives the speed test over `Usart1Link`, with
  its `FreeRtosDatalinkDriver`; its identity and its start number come
  from the RNG of the STM32, clocked by the 48 MHz of the PLL. A new
  program, `stm32f405-board-check`, in `cpp/check/stm32f405/` as the one
  of the module, starts `time` and `diag`, then runs the speed test in a
  task; it prints each line through the `RttLogSink` of the board, read
  by `scripts/logs.sh stm32f405`. It is built by the `stm32f405` preset
  with every target, so the CI compiles it. The checks that are read with
  a debugger, `time-board-check` and `datalink-board-check`, stay as they
  are.

## Running the test

1. Wire the two boards as in [Constraints](#constraints), the grounds
   joined.
2. Build the two presets; flash `stm32f405-board-check` on the flight
   controller board and `esp32c3-board-check` on the Wi-Fi module, with
   `scripts/flash.sh`.
3. In one terminal, `scripts/logs.sh stm32f405`, which resets the board;
   in another, `scripts/logs.sh esp32c3`, then reset the module.
4. Read the two reports.
5. To change the way, set the two `SENDS` of the header of the test; to
   change the baud rate, `SPEED_TEST_BAUD`. Build and flash both boards
   again.

## Risks

- A frame lost on the UART is sent again after 150 ms, not 50, and a cut
  of the wire is seen after 0.8 s, not 0.3
  ([The times of a UART](#the-times-of-a-uart)).
- On the Wi-Fi module, the receive FIFO of 128 bytes fills in 0.64 ms at
  2 Mbaud: an interrupt served late loses bytes, counted in `lostBytes`.
- On the board, the DMA overwrites the ring when the receive task is
  late: nothing tells it but the CRC of the frames it cut.
- The bench joins the boards by loose Dupont wires, whose contact already
  fails on the probe ([hardware](../../hardware/hardware.md#flight-controller-board)):
  at 2 Mbaud, errors may come from the wires rather than from the code.
- The test program of the Wi-Fi module, with every check on, fails its
  speed test when the board is not wired and running.

## Tests

- **Unit, on the laptop**: the speed test itself, two nodes over a pair
  of `MemoryLink` framed as on a UART, one frame in ten damaged, as
  `test_board_scenario.cpp` does: every record arrives once, and the
  report is made. The pure parts of the links, the ring of the frames to
  send and the divider of the baud rate, are tested on the laptop when
  they are written apart from the registers.
- **On the boards**: the board checks of `time` and `datalink` again on
  the flight controller board at 168 MHz, and the check of the Wi-Fi
  module; then the speed test at 921600 baud, one way, the other, both
  ways; then at 2 Mbaud.
- Before handing back: every preset built, the unit tests and every lint
  script run, as [setup](../../process/setup.md) says.

## Docs to update

- [datalink](../../architecture/components/datalink.md): `Usart1Link` and
  `EspUartLink` in [Variants](../../architecture/components/datalink.md#variants),
  the TBD of the UART link removed; the row of the link between the
  `flight-controller` board and the `gateway` in
  [Links](../../architecture/components/datalink.md#links): UART, 8N1,
  its baud rate; the two counts of a UART in
  [The transports](../../architecture/components/datalink.md#the-transports);
  the speed test next to the board scenario; the priority of the task of
  `datalink` below the receive tasks of the links; `held()` of the
  reliable senders; in [The values](../../architecture/components/datalink.md#the-values),
  why `ackTimeout` covers a full window queued on each way.
- [hardware](../../hardware/hardware.md): the Wi-Fi module on `uart1`,
  the TBD of its UART removed, its pins and the crossing; the crystal of
  the board and the clocks it gives.
- [build](../../process/build.md): `stm32f405-board-check` in the
  targets and the commands; `esp_driver_uart`.
- [tests](../../process/tests.md): the test between the two boards, at
  the level of the board checks, and its manual test.
- [message-ids.txt](../../../cpp/config/message-ids.txt): `TestSpeed`,
  105.

## Left to the builder

- The names of the files and of the constants, as proposed here or
  better.
- The sizes of the rings, the priorities and the stacks of the receive
  tasks, measured on the boards.
- How the rings of the board are shared between the task and the
  interrupts: a critical section or atomics.
- The events of ESP-IDF read, the threshold and the timeout of its FIFO.
- `RECORDS`, `PEER_WAIT`, `IDLE_END` and the bound of the run; the layout
  of the lines of the report.
- The rounding of the divider of USART1.

## Calls made without the owner

- The names `Usart1Link`, `EspUartLink`, `LinkSpeedTest`, `TestSpeed`,
  `stm32f405-board-check`, `datalink-stm32f405-check`.
- The clock set in the reset handler, before the static objects; an HSE
  that does not start stops the board.
- The two counts added to `TransportCounters`, rather than counters of
  the UART links alone.
- The identity and the start number from the random generator of each
  chip, in the checks only: a fixed start number would make a peer that
  stayed up take the records of a restarted board for duplicates.
- A `OneOfTypeSender` to the type of the peer, rather than a
  `ReliableSender` to its identity: the test needs no identity.
- 2000 records per sender, about 384 KB, a few seconds at 921600 baud.
- The result of the test, no loss and no duplicate, added to the `PASSED`
  or `FAILED` of the program of the Wi-Fi module; the throughput printed
  only.
- The options of a run, the baud rate and which boards send, in one
  header read by both programs, so that the two ends never differ, and a
  node knows whether its peer sends.
- `held()` added to the reliable senders, for the test to know its
  records are acknowledged: a small change to the core of `datalink`.
- The task of `datalink` one priority lower on each board, for the
  receive task of the link to fit between it and the clocks.
- The programs of the boards, `flight-controller-board` and `gateway`,
  left as they are.
- A unit test of the speed test on the laptop.
