# ADR-0003: CMSIS and LL for the peripherals of the STM32 <!-- omit from toc -->

Read by: anyone who writes a driver of the flight controller board.
Changed: never once accepted; a new ADR supersedes it.

Status: accepted
Date: 2026-11-29

## Table of contents <!-- omit from toc -->

- [Context](#context)
- [Options considered](#options-considered)
- [Decision](#decision)
- [Consequences](#consequences)

## Context

The flight controller board needs a few drivers of its own: the clocks,
the GPIO, a timer for the time, the UARTs with DMA, the bus of the
sensors, and DShot. Every build runs in the toolchain image, and the CI
downloads nothing that is not in a submodule or in the image. The board
runs FreeRTOS, and the low layers of the code run in the interrupts of
their peripherals and in the context of their callers
([ADR-0002](0002-freertos-on-the-flight-controller.md)): a driver hides no
state from its callers.

ST provides three layers: STM32CubeMX, which generates a project; the HAL,
a driver per peripheral with handles and callbacks; and the LL, inline
functions over the registers. Under all three are the CMSIS headers, the
definitions of the registers of the chip.

## Options considered

- **STM32CubeMX and the HAL.** Pro: drivers written and maintained by ST.
  Con: the project follows the generated code and its `main`; CubeMX
  cannot be in the image nor in the CI, so the generated code would be
  committed; the HAL shares the SysTick with FreeRTOS, keeps its state in
  global handles, and waits by polling.
- **The HAL, without CubeMX.** Pro: the same drivers, from a submodule,
  with no generated code. Con: the same conflicts with FreeRTOS and the
  same hidden state; DShot needs the registers anyway.
- **Drivers written by hand over the CMSIS headers and the LL.** Pro: no
  state and no allocation beyond the driver's, each driver shaped for the
  low layers; the LL reads better than the bare registers, and is used
  only where it helps. Con: each driver is written and tested here.
- **Drivers written by hand over registers defined here.** Pro: nothing
  from ST. Con: the definitions of hundreds of registers written again.

## Decision

Drivers written by hand, over the CMSIS headers of ST and of Arm, and the
LL of ST where it helps. No CubeMX and no HAL. The CMSIS headers, the LL
and the FreeRTOS kernel are git submodules under `libs/`, pinned to a
release.

## Consequences

- A driver of the board is code of this repository, tested here, with
  the rules of `cpp/`.
- Only the headers of the LL are used; the sources of the HAL in the same
  submodule are not built.
- The vector table, the start-up and the clocks are written here, with
  the rest of the node.
