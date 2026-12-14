# i2c <!-- omit from toc -->

Read by: anyone who talks to a chip over I2C, or who ports the bus to a node.
Changed: when the realisation of the bus changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
- [Variants](#variants)
- [Inside](#inside)
  - [A transfer](#a-transfer)
  - [Its end](#its-end)
  - [abort()](#abort)
  - [recover()](#recover)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)

## Code

[`cpp/lib/i2c`](../../../cpp/lib/i2c): the I2C bus, an interface and its
drivers. It is a library of drivers, not a component: it has no
responsibility of its own in the drone, so it has no manager and no line in
the [logical components](../logical-components.md#components). It is a library
of its own, rather than a part of [imu](imu.md), because the bus is shared by
design: the barometer will use it.

The program makes the bus, starts it, and gives it to the code that uses
it, by reference. `AbsI2cBus`
([abs_i2c_bus.hpp](../../../cpp/lib/i2c/include/i2c/services/abs_i2c_bus.hpp))
is that interface:

- `start()` begins a transfer, `I2cTransfer`
  ([i2c_transfer.hpp](../../../cpp/lib/i2c/include/i2c/models/i2c_transfer.hpp)):
  an address, bytes to write, bytes to read. It never waits, and answers
  `BUSY` while a transfer runs.
- The end of the transfer is told to an `AbsI2cListener`
  ([abs_i2c_listener.hpp](../../../cpp/lib/i2c/include/i2c/services/abs_i2c_listener.hpp))
  with a `TransferResult`
  ([transfer_result.hpp](../../../cpp/lib/i2c/include/i2c/types/transfer_result.hpp)):
  `OK`, `NACK` or `BUS_ERROR`.
- `abort()` ends the transfer that runs.
- `recover()` frees a bus that a device holds.

The bus serves one transfer at a time. How to share it between several users
is designed with `baro`.

## Variants

One driver per node, in its own target, which the program links:

| Driver    | Target                    | Bus                                                    |
| --------- | ------------------------- | ------------------------------------------------------ |
| `I2c1Bus` | `quadrille-i2c-stm32f405` | I2C1 of the flight controller board: PB8 SCL, PB9 SDA. |

The timing of the fast mode, 400 kHz, is computed from the clock of APB1 by
`i2c::timing::fastMode()`
([fast_mode.hpp](../../../cpp/lib/i2c/include/i2c/utilities/fast_mode.hpp)),
portable and unit tested on the laptop. `I2c1Bus::init()` fails if that clock
does not allow the fast mode; a program whose bus does not start stops.

## Inside

### A transfer

`I2c1Bus`
([i2c1_bus.hpp](../../../cpp/lib/i2c/include/i2c/stm32f405/i2c1_bus.hpp)) runs
a transfer in the interrupts of I2C1: each step on the bus, the start, the
address, a byte written, ends in an event that asks the next. Its code
follows the sequences of the reference manual of the chip.

- A read of 3 bytes or more goes through DMA 1, stream 0, channel 1: the DMA
  moves the bytes, and the end of its transfer asks the STOP. Not the
  stream 5: it is the only one of USART2_RX, kept for the telemetry of the
  ESCs.
- A read of 1 or 2 bytes follows the sequences of the reference manual for
  them, by interrupts: the DMA does not end them.
- A write goes byte by byte in the interrupt, without DMA.

The state of a transfer is guarded by `BASEPRI`, at the level of FreeRTOS, so
`start()` is safe from a task and from an interrupt at the level of those of
the bus or less urgent. The interrupts of the bus have the priority of the
most urgent that may call FreeRTOS.

### Its end

The end is told from the interrupt that sees it, once the STOP is on the
bus, which the interrupt waits for. A STOP the transfer asked is only
waited for: told again from the flags of I2C1, a STOP that ends between the
read of `MSL` and the read of `STOP` would be asked a second time, I2C1 no
longer master, and that one never comes. On the bench, one read in about
2000 failed so, until the driver remembered its STOP. After any failure,
I2C1 is reset
(`SWRST`), so that nothing left over reaches the next transfer; an error
raised after the end, as a bus error during the STOP or a glitch on the idle
bus, is cleared by the next `start()`. The end is never told from within
`start()`, as the contract says: the listener may start the next transfer.

### abort()

`abort()` ends the transfer that runs: its interrupts off first, the DMA
off, a STOP, then I2C1 reset. Once it returns, the listener is not called
for that transfer. It is called from the task that owns the bus.

### recover()

`recover()` frees a bus that a device holds, as a GY-86 pulled out in the
middle of a read leaves SDA low. It does nothing if the bus is free. Else it
takes I2C1 off, pulses SCL by hand, up to 9 times, until SDA reads high, so
that the device ends the byte it sends. Then it makes a STOP by hand, with
one pulse of SCL between its two edges of SDA: that workaround of the errata
of the chip frees a locked `BUSY`. Last, I2C1 is reset and set up again.
It answers `STUCK` if SDA still reads low.

It spins, on the cycle counter of the DWT, about 100 µs: shorter than a tick
of FreeRTOS, so it does not wait on the scheduler. It is called from a
task, never while a transfer runs; one that runs is ended first, as
`abort()` does.

## Rules not followed

- [CPP-19](../../../rules/coding-rules/cpp.md#cpp-19-one-manager-per-component):
  the bus has no manager: it is a library of drivers. The program makes
  the bus and starts it, and gives it to the backend that uses it.
- [CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected):
  the bus logs nothing: its failures are told from an interrupt, where
  nothing can be logged. A failure is returned to the caller, which logs it.

## Risks

The pitfalls of the I2C of the STM32F4, as found:

- A spurious bus error, known from the errata, costs one failed read. The
  failed-read limit of [imu](imu.md#the-state-machine) absorbs it.
- Each transfer waits for its STOP in the interrupt: about 2.5 µs, up to
  about 100 µs on a held bus, at the priority of the interrupts of the bus.
- A GY-86 pulled out in the middle of a read can end that read `OK` with
  bytes `0xFF`: one wrong sample before the next reads fail.
- Every timed spin uses the cycle counter of the DWT: a debugger that stops
  it would stall them. `abort()` and `recover()` start it again before their own.
- The end of a transfer may come before `start()` returns to its caller:
  what that asks of a caller is in the contract of
  [abs_i2c_bus.hpp](../../../cpp/lib/i2c/include/i2c/services/abs_i2c_bus.hpp).
