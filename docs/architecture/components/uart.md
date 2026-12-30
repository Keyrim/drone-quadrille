# uart <!-- omit from toc -->

Read by: anyone who reads or writes a UART of the flight controller board,
or who ports `uart` to a node.
Changed: when the realisation of `uart` changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
- [Variants](#variants)
- [Inside](#inside)
  - [Receiving](#receiving)
  - [Sending](#sending)
  - [The interrupts](#the-interrupts)
  - [The baud rate](#the-baud-rate)
- [Debt](#debt)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)

## Code

[`cpp/lib/uart`](../../../cpp/lib/uart): the UART, an interface and its
drivers. It is a library of drivers, not a component: it has no
responsibility of its own in the drone, so it has no manager and no line in
the [logical components](../logical-components.md#components), as
[i2c](i2c.md). It is a library of its own so that one code drives every
USART of the board.

It is a low layer, with no task
([ADR-0002](../../decisions/0002-freertos-on-the-flight-controller.md)): its
interrupts only tell that bytes came, and its user takes them in its own
thread. The program makes the port, with its rings, and gives it to the
code that uses it, by reference. `AbsUartPort`
([abs_uart_port.hpp](../../../cpp/lib/uart/include/uart/services/abs_uart_port.hpp))
is that interface:

- `start()` sets up the USART, its pins and its DMA, and starts receiving
  into the receive ring. It answers `BUSY` when the USART is started
  already.
- `takeReceived()` gives the bytes received since its last call, in place
  in the receive ring: nothing is copied. They come in two pieces when they
  wrap at the end of the ring, `ring::Pieces`
  ([ring_read.hpp](../../../cpp/lib/uart/include/uart/utilities/ring_read.hpp)).
- `send()` queues bytes in the send ring, all or none, and the DMA sends
  them.
- `sendInPlace()` queues a few bytes in the send ring, then a run the DMA
  sends from the memory of its owner, who leaves it there until it is sent.
- `counters()` gives what the line counted, `UartCounters`
  ([uart_counters.hpp](../../../cpp/lib/uart/include/uart/models/uart_counters.hpp)):
  the overruns, the bytes received with a framing or a noise error, and the
  laps of the receive ring ([The interrupts](#the-interrupts)).
- `stop()` stops the USART, and drops the bytes not sent yet.

The listener, `AbsUartListener`
([abs_uart_listener.hpp](../../../cpp/lib/uart/include/uart/services/abs_uart_listener.hpp)),
is told from an interrupt that bytes came: at the half or at the end of the
receive ring, or when the line goes idle. It only tells: the user wakes its
thread there, and takes the bytes in it. The contract of each call is in
those two headers.

The rings are given by the user, which sizes them for its line: the
receive ring so that its thread, told at each half of it, reads that half
before the DMA writes over it; the send ring for what it queues at once.
The user checks its sizes at compile time against `MAX_RING_SIZE` of
`UsartPort`
([usart_port.hpp](../../../cpp/lib/uart/include/uart/stm32f405/usart_port.hpp)):
a receive ring that is not empty, and no ring larger than one transfer of
the DMA.

The portable pieces, unit tested on the laptop:

- `ByteRing`
  ([byte_ring.hpp](../../../cpp/lib/uart/include/uart/services/byte_ring.hpp)):
  the send ring, whole runs of bytes pushed at its tail and read from its
  head in runs, with no lock: its owner guards it;
- `SendQueue`
  ([send_queue.hpp](../../../cpp/lib/uart/include/uart/services/send_queue.hpp)):
  what is to send, in order: the bytes of the send ring, and the runs left in
  place between them;
- `ring::received()`
  ([ring_read.hpp](../../../cpp/lib/uart/include/uart/utilities/ring_read.hpp)):
  the bytes a DMA wrote into a circular buffer between two positions;
- `ring::LapWatch`
  ([ring_read.hpp](../../../cpp/lib/uart/include/uart/utilities/ring_read.hpp)):
  whether the DMA lapped the reader of a circular buffer, from the marks
  of its half and of its end that came between two reads;
- `usart::divider()` and `usart::actualBaud()`
  ([usart_divider.hpp](../../../cpp/lib/uart/include/uart/utilities/usart_divider.hpp)):
  the divider of a baud rate, and the baud rate a divider gives.

## Variants

The code of each node, in its own target, which the program links:

| Port           | Target                     | What it is                                                                                                                                                       |
| -------------- | -------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `UsartPort`    | `quadrille-uart-stm32f405` | A USART of the flight controller board, 8N1, no flow control, through the DMA both ways; one code for every USART, given the USART, its baud rate and its rings. |
| `FakeUartPort` | None: a header of `tests/` | The test writes the bytes into the ring, as a DMA would, and calls the interrupt. For the unit tests of the libraries that read a port.                          |

`FakeUartPort`
([fake_uart_port.hpp](../../../cpp/lib/uart/tests/fake_uart_port.hpp)) is in
the `tests/` of `uart`, tested there; the unit tests of a library that uses
it add that folder to their include path.

`UsartPort`
([usart_port.hpp](../../../cpp/lib/uart/include/uart/stm32f405/usart_port.hpp))
is given what differs between two USARTs by a table of constants, one entry
per `UsartId`, in
[usart_resources.cpp](../../../cpp/lib/uart/src/stm32f405/usart_resources.cpp):
the registers, the bus of its clock, the pins and their alternate function,
the DMA, its two streams and their channel, the three interrupts. Three
USARTs are described:

| USART  | Connector | Pins                | Clock | Streams                                             |
| ------ | --------- | ------------------- | ----- | --------------------------------------------------- |
| USART1 | `uart1`   | PB6 TX, PB7 RX, AF7 | APB2  | DMA 2: stream 2 receives, stream 7 sends, channel 4 |
| USART2 | `esc`     | PA2 TX, PA3 RX, AF7 | APB1  | DMA 1: stream 5 receives, stream 6 sends, channel 4 |
| UART4  | `uart4`   | PA0 TX, PA1 RX, AF8 | APB1  | DMA 1: stream 2 receives, stream 4 sends, channel 4 |

The connectors are in [hardware](../../hardware/hardware.md#wiring), and
the frequency of each bus too. None of these streams is the one of
[i2c](i2c.md#a-transfer), DMA 1 stream 0. Of the two pins of USART2, the connector
`esc` has PA3 only: PA2 is not connected, so a port of USART2 only receives. PA0
to PA3 are also channels of TIM5, whose compare channels
[time](time.md#inside) uses without a pin.
Another USART is one more entry of the table, and its handlers
([The interrupts](#the-interrupts)).

## Inside

### Receiving

A stream of the DMA writes the bytes received into the receive ring, in
circular mode, from the start of the ring at each `start()`. Its half and
its complete transfer, and the idle line of the USART, tell the listener:
while the bytes come without a pause, the user is told at each half of the
ring; at a pause, at once.

`takeReceived()` reads the count of the stream, NDTR, to find where the DMA
is, then gives the bytes from where the user stopped up to there. It runs
in the thread of the user, never at the same time as `start()`: the user
orders the two. The receive stream has the highest priority of its DMA,
above the send stream: a byte received late is lost, a byte sent late only
waits.

### Sending

`send()` and `sendInPlace()` queue in a `SendQueue`, all or none, in a
critical section, and start the send stream on its oldest run if the stream
is idle. The port does not tell when a run left in place is sent: its owner
knows it by the answer of the other end. At the end of each run, the interrupt of the send
stream drops the run sent and starts the next. A run that fails on the bus
is dropped as if sent: the port does not send it again.

A port made with an empty send ring only receives: its TX pin and its send
stream are not set up, and `send()` answers `FAILED`.

The send ring, the run being sent and the counts are shared by the tasks
and the interrupts of the port: the critical sections of FreeRTOS guard
them.

### The interrupts

`quadrille-uart-stm32f405` defines the handlers of the interrupts of
USART1, USART2, UART4, and their streams: DMA 2 streams 2 and 7, DMA 1
streams 2, 4, 5 and 6. Each goes to the port started on its USART, if any,
through a table indexed by `UsartId`: one port of a USART at once. Their
priority is that of the most urgent interrupt that may call FreeRTOS, so that
the listener may post to an active object.

The interrupt of the USART counts the overruns and the bytes received with
a framing or a noise error, and tells the listener when the line goes idle.

The interrupt of the receive stream, at the half and at the end of the
ring, tells the listener, and marks it in a `ring::LapWatch`. A reader that
keeps up sees two marks at most between two reads: the DMA wrote less than
the whole ring. So `takeReceived()` counts a lap, in `laps`, when it finds
more: the DMA wrote over bytes not read yet. One count stands for a lap or
more. A lap by less than half the ring is not seen, and a read within a
byte of a lap may be counted as one, as a mark may count with the read
before or after its bytes.

### The baud rate

`start()` sets the divider of the baud rate, `usart::divider()`, from the
clock of the bus of the USART, read by [chip](chip.md). So a port starts
once the clocks of the chip are set, which the reset handler does
([hardware](../../hardware/hardware.md#flight-controller-board)). The baud
rate is set as near as that clock allows.

## Debt

None.

## Rules not followed

- [CPP-19](../../../rules/coding-rules/cpp.md#cpp-19-one-manager-per-component):
  `uart` has no manager: it is a library of drivers. The program makes the
  port, and gives it to the code that uses it.
- [CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected):
  `uart` logs nothing: what goes wrong on the line is seen in an interrupt,
  where nothing can be logged, and is counted. A failure of `start()` or
  `send()` is returned to the caller, which logs it.

## Risks

- `quadrille-uart-stm32f405` defines the handlers of USART1, USART2, UART4,
  DMA 1 streams 2, 4, 5 and 6, and DMA 2 streams 2 and 7 in every program that
  makes a `UsartPort`, whichever USART it drives. A later user of one of those
  streams, or of those interrupts, in such a program gets a link error.
- `UsartPort` uses at most the first `MAX_RING_SIZE` bytes of a ring,
  0xFFFF: a ring is moved by one transfer of the DMA, and NDTR, which counts
  it, has 16 bits.
- A second `start()` on a USART started already, by the same port or by
  another, answers `BUSY`: one port of a USART at once.
- A port made with an empty send ring only receives: its `send()` answers
  `FAILED`, whatever it is given.
- The DMA writes over the receive ring when its user is too late. The port
  counts it in `laps`, but for a lap by less than half the ring, which only
  the bytes the user finds, cut, show
  ([The interrupts](#the-interrupts)).
- The receive stream stops for good on a transfer error of the DMA: its
  error interrupt is not enabled.
