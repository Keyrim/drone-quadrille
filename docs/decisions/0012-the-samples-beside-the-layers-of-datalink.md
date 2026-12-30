# ADR-0012: The samples go beside the layers of `datalink` <!-- omit from toc -->

Read by: anyone who sends something heavy to the ground, or who changes how the
samples of the telemetry are delivered.
Changed: never once accepted; a new ADR supersedes it.

Status: proposed
Date: 2026-12-29

## Table of contents <!-- omit from toc -->

- [Context](#context)
- [Options considered](#options-considered)
- [Decision](#decision)
- [Consequences](#consequences)

## Context

The owner wants a megabyte of telemetry a second from the board to the ground. By the
[reliable delivery](0005-the-protocol-of-datalink.md), 26 to 31 KB/s went through the `gateway`. Each
200 bytes cost an envelope, a copy per layer, an acknowledgement per hop and one from end to end.
The board has 128 KB of RAM, most of it taken: a record is held there until the ground
acknowledges it, so the RAM bounds the rate times the round trip, Wi-Fi included.

## Options considered

- **The layers as they are, a faster UART and larger windows.** Pro: nothing new. Con: the cost per
  200 bytes stays, for the processor of both boards, and the board holds what the Wi-Fi delays.
- **Larger blocks through the layers.** Pro: one path. Con: every message pays for the largest
  buffer, in each queue of each layer.
- **Datagrams with no acknowledgement.** Pro: the simplest, and no RAM held. Con: the Wi-Fi loses
  some all the time, and the recording has gaps.
- **A lane of its own, acknowledged hop by hop.** Pro: a block fills a Wi-Fi frame and is written
  once; the board holds it for the time of the UART only. Con: a second protocol in `datalink`, and
  no guarantee from end to end.

## Decision

The samples go by a bulk lane, beside the layers, acknowledged hop by hop. Everything else stays on
the layers, with the guarantee of ADR-0005.

## Consequences

- A sample may be lost: when the lane is full, when the `gateway` restarts, or when the `gateway`
  lets go of a block to keep up. The board logs what its full lane refused. A block lost further on
  is told by a later one of the same start: when none comes, or when the board restarts, nothing
  tells it.
- What the `gateway` holds adds to what the board holds in a cut of the Wi-Fi.
- The drone, the `gateway` and the `backend` are updated together.
- How it works and what it carries are in
  [datalink](../architecture/components/datalink.md#the-bulk-lane).
