# Design: the logs of the boards on the ground <!-- omit from toc -->

Read by: whoever plans or builds the start of `datalink` in the programs
of the flight controller board and of the Wi-Fi module, and the owner who
approves it.
Changed: while this step is designed, after the owner's approval. A work
document: the lasting design goes to the docs of
[Docs to update](#docs-to-update).

## Table of contents <!-- omit from toc -->

- [Intent](#intent)
- [Goals, non-goals, anti-goals](#goals-non-goals-anti-goals)
- [Constraints](#constraints)
- [Approaches](#approaches)
- [The behaviour expected](#the-behaviour-expected)
- [What changes](#what-changes)
- [Tests](#tests)
- [Risks](#risks)
- [Docs to update](#docs-to-update)
- [Left to the builder](#left-to-the-builder)
- [Calls made without the owner](#calls-made-without-the-owner)

## Intent

In simulation, the logs of every program already reach one file on the
laptop, the log of the ground
([diag](../../architecture/components/diag.md#the-log-of-the-ground)):
`GroundLogSink` is a sink like the others, which hands each line to the
[reliable delivery](../../architecture/components/datalink.md#the-reliable-delivery)
of `datalink`, and the `backend` writes what it receives. The programs of
the boards do not start `datalink`
([main.cpp](../../../cpp/app/flight-controller/board/main.cpp) of the
board, [main.cpp](../../../cpp/app/gateway/main.cpp) of the `gateway`):
their logs are read over RTT and USB only, with a cable.

The owner wants the logs of the real drone on the ground, over the air,
as in simulation: read with no cable plugged in, in flight first, and kept
with every flight and its errors
([QG-3](../../specs/context.md#quality-goals)). The libraries are all
there, and the whole chain, board to `gateway` to ground, is measured on
the bench by the speed test of the path `CHAIN`
([datalink](../../architecture/components/datalink.md#variants)). What is
missing is the two programs that start them.

## Goals, non-goals, anti-goals

Goals:

- The flight controller board sends its lines to the `backend`, through
  the `gateway`.
- The `gateway` relays them, and sends its own lines to the `backend` too.
- Each board has an identity read from its hardware, the same at each
  power-up ([concepts](../../architecture/concepts.md#identity)).

Non-goals:

- The display time of the lines of a board: they reach the file with the
  system time of their node, `+` then its seconds since start-up. The
  ground giving a board its display offset comes later, by the owner's
  choice.
- The `gateway` holding the lines of the board while the Wi-Fi is down:
  the lines wait on the board, by the owner's choice.
- How many seconds of a loss of the link the board holds, the TBD of
  QG-3: sized once the rate of the logs of the flight software is known.
- The lines written before `datalink` starts reaching the ground.
- The `heartbeat` line of the simulated drone, on the boards.

Anti-goals:

- A node held by the ground when it logs: a log never waits for the link,
  the Wi-Fi or the `backend`; it copies the line into a slot, or counts it
  lost.
- A second mechanism of keeping and sending again beside the reliable
  delivery: the lines use it as they are.

## Constraints

- On a board, no allocation once started
  ([CPP-7](../../../rules/coding-rules/cpp.md#cpp-7-no-dynamic-allocation-on-a-board-once-started)):
  the slots of the lines, and the buffers of `datalink`, are static.
- The managers are made in the order of their dependencies, each used
  once its `init()` succeeded
  ([CPP-21](../../../rules/coding-rules/cpp.md#cpp-21-a-program-starts-its-managers-in-order)).
- The RAM of the flight controller board: a line held takes 216 bytes,
  and a node of one link about 14 KB
  ([datalink](../../architecture/components/datalink.md#the-memory)).
- The `backend` is unchanged: it already receives from any node of its
  table.

## Approaches

- **The existing pieces started in the `main.cpp` of each program**,
  as the simulated drone and the `backend` do. Chosen: everything it
  needs is built and measured; the programs stay the one place that knows
  the drivers of its node.
- **A log proxy on the `gateway`** that keeps the lines of the board while
  the Wi-Fi is down, so that the board needs fewer slots. Not chosen, by
  the owner: the lines wait on the board, and the relay stays generic.
- **A start-up code shared by the nodes.** Not chosen: each node has its
  own drivers, links and capacities, and the programs are short.

## The behaviour expected

On each node that sends its lines, the flight controller board and the
`gateway`:

1. Each line written once `datalink` runs goes to the sink of its node,
   RTT or USB, and to the ground. A line written before goes to the sink
   of its node only.
2. A line is held on its node until the `backend` acknowledges it: while
   no `backend` is heard, while the Wi-Fi is down, and across a restart of
   the `backend`, the next one heard receiving what is held.
3. A node holds `KEPT_LINES` lines. A line that finds them full is dropped
   and counted; the count goes to the ground as a warning of `diag`,
   `N log lines lost`, before the next line kept.
4. The `gateway` relays the lines of the board without holding them: a
   line it cannot send on, the Wi-Fi down, is sent again by the board
   after `RELIABLE_RETRY`.

On the ground, the lines of the boards are in the log of the ground, each
with the type and the identity of its node, as those of the simulated
drones; their display time is `+` then the system time of their node.

## What changes

The flight controller board,
[main.cpp](../../../cpp/app/flight-controller/board/main.cpp): after
`time` and `diag`, its identity read, then `DatalinkManager`, of type
`FLIGHT_CONTROLLER`, over `Usart1Link` and `FreeRtosDatalinkDriver`, one
link, timed by `UART_TIMING`; then a `GroundLogSink` over
`ReliableSenderBuffers<1, KEPT_LINES>`, added to `diag`; then the
scheduler, as today.

The `gateway`, [main.cpp](../../../cpp/app/gateway/main.cpp): after
`time` and `diag`, `WifiManager` over `EspWifiDriver`, with the Wi-Fi
values of the configuration; then its identity read, then
`DatalinkManager`, of type `GATEWAY`, over `EspDatalinkDriver`, two links:
`EspUartLink` towards the board, `UART_TIMING`, and `EspUdpLink` on
`QUADRILLE_DATALINK_PORT` towards the ground, `UDP_TIMING`, each with a
window of 16, as the relay of `CHAIN`; then its `GroundLogSink`.

The identity and the start number of a board:

| Node                    | Identity                                                              | Start number                                     |
| ----------------------- | --------------------------------------------------------------------- | ------------------------------------------------ |
| Flight controller board | The unique ID of the STM32, 96 bits, hashed to 64 bits.               | A word of the RNG of the STM32.                  |
| Wi-Fi module            | The base MAC address of the ESP32-C3, from its eFuses, 48 bits in 64. | `esp_random()`, once the Wi-Fi is started.       |

Each is read by a function of the target of its node in `datalink`, beside
[random_number.hpp](../../../cpp/lib/datalink/include/datalink/linux/random_number.hpp)
of the laptop; the hash and the packing are portable code, unit tested on
the laptop. The RNG of the STM32 is read as the speed test of the board
reads it
([uart_speed_check.cpp](../../../cpp/lib/datalink/tests/stm32f405/uart_speed_check.cpp)),
moved from the test to the library.

The baud rate of the UART between the two boards: one value of the
configuration, which both programs take, 921600, the rate measured on the
bench; 2 Mbaud loses bytes on loose wires
([datalink](../../architecture/components/datalink.md#risks)).

`KEPT_LINES`: 64 on each board, about 14 KB on the flight controller
board; provisional, until the rate of the logs is known.

## Tests

- Unit tests, on the laptop: the hash of the unique ID of the STM32, and
  the packing of the MAC address, to 64 bits.
- The presets `linux`, `stm32f405` and `esp32c3` build; the unit tests and
  every lint script pass.
- On the bench, the board and the module flashed, the `backend` on the
  laptop, manually:
  - the log of the ground holds the lines of a `flight-controller` and of
    a `gateway`, each with its identity;
  - each identity is the same after a reset of its board, and the start
    number differs;
  - the `backend` stopped for 15 s then started again: the lines the board
    wrote meanwhile are in the new file.

## Risks

- `GroundLogSink::write()` takes the lock of `datalink` to copy a line: a
  task of high priority that logs may wait for the task of `datalink`
  while it holds it.
- The board holds 64 lines, about 14 KB of its RAM, which the flight
  software will want: the count is revisited with the rate of its logs.
- Two boards whose unique IDs hash to the same 64 bits share an identity;
  at a few boards, the odds are negligible.

## Docs to update

- [diag](../../architecture/components/diag.md): the log of the ground on
  the boards, its TBD removed; `KEPT_LINES` on a board in its risks.
- [datalink](../../architecture/components/datalink.md): where a board
  reads its identity and draws its start number, its TBD removed; the baud
  rate of the UART link in its links.
- [setup](../../process/setup.md#logs): the lines of the boards in the log
  of the ground too, and their `+` time.
- [tests](../../process/tests.md): the manual test of the bench.

## Left to the builder

- The names of the files, of the functions and of the value of the baud
  rate.
- The hash of the unique ID, FNV-1a or as good.
- Whether `datalink` of the board starts before the scheduler or in a
  task of start-up, as `FreeRtosDatalinkDriver` allows.
- The capacities of `datalink` on each board: the nodes, the neighbours,
  the blocks received, from those of the speed test and of the relay.
- What each program does when the start of `datalink` or of the Wi-Fi
  fails, as for `time` and `diag` today.

## Calls made without the owner

- The identity from the unique ID of the STM32 hashed, and from the MAC
  address of the ESP32-C3.
- The start number from the RNG of each chip, on the module once the
  Wi-Fi is started.
- The baud rate as one value of the configuration, at 921600.
- `KEPT_LINES` at 64 on each board.
- The `gateway` sends its lines by the same `GroundLogSink`.
- The lines before `datalink` starts stay on the sink of their node.
