# The levers of the throughput of `WIFI` — design

## Intent

On the bench, `WIFI` carried about 60 KB/s one way, near 2 % of what the radio of the
ESP32-C3 can do. Two causes fit the figures, and the figures cannot tell them apart:

- **A, the round trip.** A neighbour has at most 16 `DATA` in flight; 16 records over a
  round trip of about 50 ms give about 60 KB/s. The ping gives about 10 ms: the nodes would
  add the rest.
- **B, the packets.** The module, lwIP or the radio cannot take more datagrams per second;
  the frames queue, and the round trip grows to 50 ms.

The owner wants one bench session to tell them apart, when the boards come back. The code
is prepared now, with the boards absent: three levers, and the measure that reads them.

## Goals

- The link layer measures the round trip of its `DATA`, and the speed test reports it.
- The number of `DATA` in flight per neighbour is set per link, up to 63.
- A UDP link carries several blocks in one datagram.
- Each lever is a setting of the speed test, so a run changes it by a rebuild.

## Non-goals

- The window of the reliable delivery stays 64 records, acknowledged every 50 ms: at the
  same round trip, it caps a stream near 120 to 160 KB/s. It is the next lever, if the bench
  reaches it.
- The power save of the laptop, the bands of the Wi-Fi: the owner rules them out.
- The UART links keep their framing and their window of 16.

## Anti-goals

- A link that loses or duplicates a message under the new settings.
- Two nodes of the old and the new format of UDP that take each other's datagrams as
  blocks: they must ignore each other, and count it.

## Approaches

The owner chose to prepare the three levers together, so that one bench session runs them
all. Considered for the datagrams:

- **Several blocks per datagram, in the UDP links (chosen).** The link layer does not see
  it. A block stays at most `BLOCK_SIZE`, so a message relayed to the UART still fits.
- **Bigger blocks on UDP.** More bytes per slot, so a higher cap; but a block bigger than a
  UART block cannot be relayed to the flight controller without cutting it.

Packing alone does not raise the cap of A: the window counts frames, not bytes. It helps
under B, and with a bigger window.

## Design

### The round trip

- On the `ACK` of a `DATA` sent once, the link layer takes the time since its send. A
  `DATA` sent again is not measured: its `ACK` may answer any of its sends.
- `LinkLayerCounters` gets `roundTrips`: how many were measured, their total, the shortest
  and the longest. The speed test reports, per link, the count, the mean, the shortest and
  the longest.
- The times are those of the turns of the thread of `datalink`: 1 ms on the laptop; on the
  boards, the tick, or the block received that wakes the thread.

### The window per link

- `LinkConfig` gets `window`, the most `DATA` in flight per neighbour: by default
  `MAX_IN_FLIGHT_PER_NEIGHBOUR`, 16; at most 63, so the ids in flight stay inside the bitmap
  of 64 ids of the receiver. The protocol does not change.
- `LinkLayer` takes it at construction, and checks it.
- Each program sizes the storage of its link layers for the windows of its links.
- `speed_test_settings.hpp` gets `SPEED_TEST_UDP_WINDOW`, the window of the UDP links of the
  path, 16 by default. The nodes of the speed test size their storage and their queue of
  reception from it. A slot costs about 300 bytes per neighbour, about 19 KB at 63; the
  queue of reception, two windows of blocks, about 33 KB more on the module.

### Several blocks per datagram

- A datagram is a format byte, `0xB1`, then blocks, each after its length on one byte. The
  format byte is no kind of block: a node of the old format counts the new datagrams as
  malformed, and a node of the new format drops an old datagram and counts it in
  `droppedMalformed`, a new counter of `TransportCounters`.
- `send()` appends the block to the datagram held for its neighbour. It sends that datagram
  first when the block does not fit in it, or when the neighbour is another one. One
  datagram is held per link.
- `broadcast()` sends its block at once, alone in its datagram.
- `AbsLink` gets `flush()`, which sends the datagram held, and returns how many blocks the
  transport refused since the last flush, those `send()` had answered `OK` included.
  `LinkLayer::flush()` calls it and counts them in `transportRefused`. The manager flushes
  every link layer at the end of each turn. The UART links send each block at once: their
  `flush()` does nothing, and returns 0.
- A block waits at most until the end of its turn.
- The size of a datagram is a parameter of each UDP link: `UDP_DATAGRAM_SIZE`, 1400 bytes by
  default, below the 1472 bytes of a UDP payload in one Wi-Fi frame. The size of one block,
  `BLOCK_SIZE + 2`, gives one block per datagram, as today.
- `speed_test_settings.hpp` gets `SPEED_TEST_DATAGRAM_SIZE`.
- Every program uses the default, 1400: the backend, the simulation, the gateway. The old
  format is not kept: every node of a network is built again.

### The bench, later

`WIFI`, one way then both ways, with a window of 16, 32 and 63, each with one block per
datagram and with 1400 bytes:

- the throughput grows with the window, the shortest round trip steady: A;
- the throughput stays, the round trip grows with the window: B; packing should then raise
  it.

### What else changes

- `datalink.md`: the round trip, the window per link, the format of a datagram, the flush
  of a turn, the settings of the speed test, the risks.
- ADR-0005, still proposed: over UDP, a datagram carries several blocks.
- The unit tests of each part, on the laptop; the boards are absent, and nothing is checked
  on them.

## Left to the builder

- The names of the fields and of the functions, within the rules of the repository.
- How `UdpLink` and `EspUdpLink` share the code that packs and cuts a datagram.
