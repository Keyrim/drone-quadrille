# chip <!-- omit from toc -->

Read by: anyone who writes a driver that needs the clocks or the DMA of
its chip, or who ports `chip` to a node.
Changed: when the realisation of `chip` changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
- [Variants](#variants)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)

## Code

[`cpp/lib/chip`](../../../cpp/lib/chip): what the chip of a node gives its
drivers, the clocks of its buses and the address its DMA takes. It is a
library of drivers, not a component: it has no responsibility of its own in
the drone, so it has no manager and no line in the
[logical components](../logical-components.md#components). It is a library
of its own so that the drivers of several components use the chip with one
code, not with a copy each.

`chip` reads the clocks, it does not set them: the start-up of the node does
([startup.cpp](../../../cpp/node/stm32f405/startup.cpp)).

## Variants

| Code                                                                                                                            | Target                     | What it is                                                                                                                                                  |
| ------------------------------------------------------------------------------------------------------------------------------- | -------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `chip::apb` ([apb_clock.hpp](../../../cpp/lib/chip/include/chip/utilities/apb_clock.hpp))                                       | `quadrille-chip`           | The clock of an APB bus of the STM32F4 and of its timers, computed from the clock of AHB and the prescaler of the bus. Portable, unit tested on the laptop. |
| `chip::apbClockHz()`, `chip::apbTimerClockHz()` ([apb_clocks.hpp](../../../cpp/lib/chip/include/chip/stm32f405/apb_clocks.hpp)) | `quadrille-chip-stm32f405` | The clocks of APB1, APB2 and their timers on the STM32F405, read at each call from `SystemCoreClock` and `RCC_CFGR`.                                        |
| `chip::dmaAddressOf()` ([dma_address.hpp](../../../cpp/lib/chip/include/chip/stm32f405/dma_address.hpp))                        | `quadrille-chip-stm32f405` | The address of bytes or of half words as the DMA of the STM32F405 takes it, a number of 32 bits.                                                            |

## Rules not followed

- [CPP-19](../../../rules/coding-rules/cpp.md#cpp-19-one-manager-per-component):
  `chip` has no manager: it is a library of drivers, whose functions hold no
  state. A driver calls them.

## Risks

- The clock of the timers is twice that of a divided bus, as on every
  STM32F4 whose `TIMPRE` is 0. The STM32F405 has no `TIMPRE`; a chip of the
  family that has one and sets it runs its timers faster than `chip` says.
- A driver that computes its settings from a clock keeps them: a change of
  the clocks after the start-up is not followed.
