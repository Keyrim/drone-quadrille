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
  - [The shared bus](#the-shared-bus)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)

## Code

[`cpp/lib/i2c`](../../../cpp/lib/i2c): the I2C bus, an interface and its
drivers. It is a library of drivers, not a component: it has no
responsibility of its own in the drone, so it has no manager and no line in
the [logical components](../logical-components.md#components). It is a library
of its own, rather than a part of [imu](imu.md), because the bus is shared by
design.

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

The bus serves one transfer at a time. Several users share it through
[the shared bus](#the-shared-bus).

## Variants

The code of each node, in its own target, which the program links:

| Driver    | Target                    | Bus                                                    |
| --------- | ------------------------- | ------------------------------------------------------ |
| `I2c1Bus` | `quadrille-i2c-stm32f405` | I2C1 of the flight controller board: PB8 SCL, PB9 SDA. |

The timing of the fast mode, 400 kHz, is computed from the clock of APB1,
read by [chip](chip.md), by `i2c::timing::fastMode()`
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

The state of a transfer is guarded by a critical section of `I2c1Bus` itself,
an `act::os::CriticalSection` of
[act_os](../../../libs/ACT-Cpp-Packages/lib/act_os/README.md). On FreeRTOS it
masks the interrupts up to the level of the kernel, `BASEPRI` at
`configMAX_SYSCALL_INTERRUPT_PRIORITY`, so `start()` is safe from a task and
from an interrupt at the level of those of the bus or less urgent. Nothing is
called out of `I2c1Bus` inside it. The interrupts of the bus have the priority
of the most urgent that may call FreeRTOS.

### Its end

The end is told from the interrupt that sees it, once the STOP is on the
bus, which the interrupt waits for. A STOP the transfer asked is only
waited for, never asked again. After any failure, I2C1 is reset (`SWRST`),
so that nothing left over reaches the next transfer; an error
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

### The shared bus

`SharedI2cBus`
([shared_i2c_bus.hpp](../../../cpp/lib/i2c/include/i2c/services/shared_i2c_bus.hpp))
is the arbiter of a bus that several users share. It is portable code, tested
on the laptop over a fake bus. The program makes it over the bus and a critical section, and makes
one port of it for each user, `I2cBusPort`
([i2c_bus_port.hpp](../../../cpp/lib/i2c/include/i2c/services/i2c_bus_port.hpp)):
an `AbsI2cBus` of its own, which the user is given as it would be given the
bus. Neither `I2c1Bus` nor the backends change. The contract of each call is
in those two headers; what they do not say is below.

- A transfer that finds the bus taken waits for its turn instead of
  failing: `start()` answers `OK`, and the transfer starts once the bus is
  free: from the interrupt of the end of the one before, or from the task that
  ends an abort or a recovery. A port has one transfer at a time: a second
  answers `BUSY`, as the contract of the bus says.
- The end of a transfer is told to its listener first, so that a step that
  chains its transfers keeps the bus; then a transfer that waits starts. When
  several wait, the first port made goes first.
- `abort()` through a port touches only the transfer of that port: one that
  waits is dropped, one that runs is aborted on the bus, and a transfer of
  another port is never touched. An end that comes during an abort is
  dropped.
- `recover()` through a port ends the transfer of that port first. When the
  bus serves no other port, it holds the bus, the transfers started meanwhile
  waiting, and recovers it. When the bus serves another port, it does nothing
  and answers `OK`: the transfer that runs ends in a failure if a device holds
  the bus, and the next probe recovers it.
- The state of the arbiter is shared by the tasks of the users and by the
  interrupts of the bus, so a critical section guards it: an
  `act::os::CriticalSection`, which the program gives it. On the board it
  masks the interrupts up to the priority of FreeRTOS, as the section of
  `I2c1Bus` does; on Linux, where the unit tests run, it is a mutex that
  asserts when a thread takes it twice. The arbiter calls no listener inside
  it, as a listener may post to its component, and no `abort()` or
  `recover()` of the bus, as they spin up to about 100 µs. It calls `start()`
  of the bus inside it, in its own `start()` and `startWaiting()`
  ([shared_i2c_bus.cpp](../../../cpp/lib/i2c/src/services/shared_i2c_bus.cpp)),
  so that no task slips between the choice of a transfer and its start.
- There, two sections nest: the one of the arbiter outside, the one of
  `I2c1Bus::start()` inside. act_os allows a section taken inside another and
  given back first; only one section taken twice is an error, which its ports
  assert. On FreeRTOS, in a task, the kernel counts the nested sections and
  unmasks at the last one; in an interrupt, and before the scheduler starts,
  each section saves the mask it found and puts it back. So the program gives
  the arbiter a section of its own, never one that the bus takes; that of
  `I2c1Bus` is its private member. Nothing posts, notifies, or starts or stops
  a timer inside either section. No unit test checks the nesting: the Linux
  port nests two mutexes whatever the code does, and every test that starts a
  transfer already nests the two sections. The board checks are the test of it
  on the board.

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
- A STOP asked a second time, once I2C1 is no longer master, never comes. On
  the bench it failed one read in about 2000, at a fixed phase of the FreeRTOS
  tick, until a STOP the transfer asked was only waited for.
- A GY-86 pulled out in the middle of a read can end that read `OK` with
  bytes `0xFF`: one wrong sample before the next reads fail.
- Every timed spin uses the cycle counter of the DWT: a debugger that stops
  it would stall them. `abort()` and `recover()` start it again before their own.
- A device that holds the bus fails every user of it: all are lost, all
  probe, and a probe recovers the bus once no other user's transfer runs.
- The arbiter is code shared by tasks and by interrupts. Its unit tests check
  its rules, not the timing of the interrupts: the bench does.
- The end of a transfer may come before `start()` returns to its caller:
  what that asks of a caller is in the contract of
  [abs_i2c_bus.hpp](../../../cpp/lib/i2c/include/i2c/services/abs_i2c_bus.hpp).
