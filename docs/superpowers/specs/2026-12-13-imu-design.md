# Design: imu, the first sensor <!-- omit from toc -->

Read by: whoever plans or builds `imu` and the I2C bus of the flight
controller board, and the owner who approves it.
Changed: while this step is designed, after the owner's approval. A work
document: the lasting design goes to the docs of
[Docs to update](#docs-to-update).

## Table of contents <!-- omit from toc -->

- [Intent](#intent)
- [Goals, non-goals, anti-goals](#goals-non-goals-anti-goals)
- [Constraints](#constraints)
- [Approaches](#approaches)
- [The behaviour expected](#the-behaviour-expected)
  - [The compass](#the-compass)
- [The interface](#the-interface)
- [What changes](#what-changes)
- [Tests](#tests)
- [Risks](#risks)
- [Docs to update](#docs-to-update)
- [Left to the builder](#left-to-the-builder)
- [Calls made without the owner](#calls-made-without-the-owner)

## Intent

`imu` gives the angular rates, the accelerations and the magnetic field
([logical components](../../architecture/logical-components.md#components)),
from the MPU-6050 and the HMC5883L of the
[GY-86 board](../../hardware/hardware.md#gy-86-board). Nothing of it
exists yet: no doc, no code, and no I2C driver on the flight controller
board.

The owner's question that shapes it: what paces the control loop. The
MPU-6050 says when a sample is ready on its INT pin; `imu` takes that as
the beat: at each data ready, it reads a sample and hands it to its
listener, and the control loop, later, runs on that call. A watchdog
watches that the beat goes on.

What the owner wants of it:

- a clean asynchronous interface;
- the real case first: the GY-86 over I2C, read with DMA, on the board;
- a small state machine that starts the IMU, measures, watches, and
  recovers it, generic: it knows no IMU in particular;
- the code split so that a virtual backend, for the simulation, or the
  backend of another IMU plugs in later with nothing above it changing;
  the simulation must then be able to raise the errors that the real code
  returns;
- to see it work: a test program of the board that shows the values, and
  the loss of the IMU when the GY-86 is unplugged, then its recovery when
  it is plugged back.

## Goals, non-goals, anti-goals

Goals:

- `imu` measures on the flight controller board, at the rate of the data
  ready of the MPU-6050, with the magnetic field of the HMC5883L.
- A generic state machine: start (probe, configure), measure, watchdog,
  loss, recovery.
- The backend of the GY-86: its steps over I2C1, read with DMA.
- An I2C driver for I2C1 of the board: asynchronous, with DMA, and able
  to free a bus left blocked by an unplugged device.
- A test program of the board, `imu-board-check`, that logs the values
  and each change of state.
- The docs of what is added ([Docs to update](#docs-to-update)).

Non-goals:

- The virtual backend, and the model of a drone for Gazebo, which does not
  exist: later, by the owner's choice. The split is ready for them.
- The built-in self-test of the chips: not at each start, by the owner's
  choice. The self-test of `imu` is: the chips answer, and take their
  configuration.
- The consistency of the sensors with each other, the other half of the
  self-test of [power-up](../../specs/scenarios/power-up.md): it crosses
  sensors, so it lives where they meet, later.
- The calibration: still the TBD of
  [logical components](../../architecture/logical-components.md#components).
- The system error of a lost IMU: [diag](../../architecture/components/diag.md)
  has no system errors yet. Where it will be raised and cleared, a `TBD`
  comment says so; `diag` is not extended by this step, by the owner's
  choice.
- The axes of the drone: the measurements are in the axes of the
  MPU-6050 ([The interface](#the-interface)).
- `imu` in the program `flight-controller`: started there once a consumer
  exists, `attitude-estimation`.
- The barometer on the same bus: the I2C driver serves one transaction at
  a time; its sharing is designed with `baro`.
- The values as [parameters](../../architecture/concepts.md#parameters):
  constants until `params` exists.

Anti-goals:

- The listener called from an interrupt.
- A state that waits for ever: each one leaves on a result, a deadline,
  the watchdog or the retry delay.
- A wait on the bus while MEASURING: the steps end in interrupts. Only
  freeing a blocked bus, in PROBING, spins, for about 100 µs: its nine
  clock pulses are shorter than a tick of FreeRTOS.
- The state machine knowing a register, an address or the I2C.
- A bus blocked until the board is power-cycled.
- An allocation once started
  ([CPP-7](../../../rules/coding-rules/cpp.md#cpp-7-no-dynamic-allocation-on-a-board-once-started)).

## Constraints

- I2C1 of the board: PB8 SCL, PB9 SDA, pull-ups of 4.7 kΩ on the board,
  to the `sensor_board` connector and the I2C of the `GPS?` connector
  ([schematic](../../../libs/drone-fc2-hw/flight-controller/Docs/Flight_Controller_Schematic.md)).
  The barometer is on it too.
- INTA of the GY-86, the INT of the MPU-6050, is wired by the owner to pin
  2 of `sensor_board`, `MPU_CS`, PA15 of the STM32: free, the IMU being on
  I2C, and an external interrupt line, EXTI15. PA15 is JTDI at reset; the
  board is debugged over SWD only, so it is free.
- The HMC5883L is on the bus only once the I2C bypass of the MPU-6050 is
  enabled. Unplugged, the GY-86 loses its power: plugged back, the
  MPU-6050 is asleep and its bypass off, so it is configured again in
  full.
- The I2C of the STM32F4 can stay busy after a glitch on the bus, and a
  device unplugged during a transfer can hold SDA low.
- Drivers written by hand over CMSIS and the LL of ST
  ([ADR-0003](../../decisions/0003-cmsis-and-ll-drivers-on-the-stm32.md)).
- A low layer has no thread, a high layer has its own
  ([ADR-0002](../../decisions/0002-freertos-on-the-flight-controller.md));
  the active object is TBD, so a piece that needs a task writes its own
  for now, as `datalink` does
  ([technology](../../architecture/technology.md#choices)).
- `TimeManager::now()` may be called from an interrupt; the countdowns and
  the periodic calls are made in the task of their clock
  ([time](../../architecture/components/time.md#inside)).
- A watchdog of the flight's beat is on the logical clock, so that a
  paused or accelerated simulation never fires it wrongly
  ([QG-2](../../specs/context.md#quality-goals),
  [concepts](../../architecture/concepts.md#time)); a timeout on a
  communication is on the system clock.
- The rules of [cpp](../../../rules/coding-rules/cpp.md): a failure is an
  enum at `OK`, and `std::optional` says that a value is absent (CPP-15);
  a failure is logged where it is detected (CPP-18); one manager (CPP-19);
  the code of a node in its own folder, no preprocessor condition
  (CPP-10).

## Approaches

Where the line runs between the generic state machine and what is proper
to an IMU.

- **A backend of steps.** The backend offers asynchronous steps: probe,
  configure, read; and it says when data is ready. Each step answers with
  `OK` or a failure of an enum shared by every backend. The state machine
  chains them and alone holds the deadlines, the watchdog, the retries
  and the recovery. Chosen by the owner: the handling of the errors is
  written once, tested on the laptop with a fake backend that fails the
  step a test asks; that fake is nearly the virtual backend, which then
  sends the real state machine down its error paths. Another IMU writes
  its three steps. Its cost: the steps must suit every IMU; what is
  proper to one hides in its `configure`, as the bypass of the HMC5883L.
- **A backend on its own.** The backend runs its start and its reads
  itself, and reports samples or a fault; the generic part is the
  watchdog and a restart. Not chosen: start, retries and recovery are
  written again in each backend, the virtual one would imitate the faults
  rather than drive the real code through them, and the state machine
  would not be generic.
- **A table of registers played by the state machine.** Not chosen: too
  rigid for the waits and the bypass, and a virtual backend would have to
  play registers.

## The behaviour expected

The beat, at each sample of the MPU-6050:

1. The MPU-6050 raises INTA. The interrupt of PA15 reads the logical time,
   the time of the sample, and wakes the task of `imu`.
2. The task asks the backend to read. The read runs on DMA and ends in an
   interrupt, which wakes the task again.
3. In the task, the state machine takes the result, and the manager calls
   the listener with the [data](#the-interface).

The states, inside the state machine:

```text
PROBING ──OK──> CONFIGURING ──OK──> MEASURING
   ^  │failed         │failed           │ no data ready for WATCHDOG,
   │  └─────> LOST <──┴─────────────────┘ or READ_FAILURES reads failed in a row
   └── after RETRY_DELAY ──┘
```

- **PROBING**: the backend frees the bus if it needs to, then checks that
  the MPU-6050 answers and is the one expected.
- **CONFIGURING**: the backend sets the chips up: the MPU-6050 woken, its
  rate, ranges, filter and INT; the bypass; the HMC5883L, probed then set
  up. A compass that fails here does not fail the step
  ([the compass](#the-compass)).
- **MEASURING**: each data ready makes a read. A read that fails gives
  the listener a sample with no values; `READ_FAILURES` in a row, or no
  data ready for `WATCHDOG`, and the IMU is lost.
- **LOST**: nothing is asked of the backend; after `RETRY_DELAY`, PROBING
  again. Reaching LOST logs why
  ([CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected)),
  and is where the system error will be raised; reaching MEASURING again
  is where it will be cleared: each place has its `TBD` comment.

Each step has a deadline, `STEP_DEADLINE`: a step that has not answered by
then failed, and the backend aborts it.

A failure that repeats does not flood the logs, and each is still logged
where it is detected
([CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected)):
the first of a run as a warning, the next ones of the same run in debug,
and the end of the run in info, with how many failed. A run: the probes
failed while LOST; the compass reads failed while MEASURING.

The start: the program makes the I2C bus and starts it before `imu`
([What changes](#what-changes)). `ImuManager::init()` returns `true` once
its task and its interrupt are set up, whatever the chips answer; it then
starts in PROBING. An IMU missing at power-up is LOST, then tried again
until it answers, as the self-test of
[power-up](../../specs/scenarios/power-up.md) retries until it passes.
`init()` fails only on what a retry cannot mend: a task or an interrupt
that cannot be set up.

### The compass

The compass never holds the gyroscope back, by the owner's choice: no
mode of [flight](../../specs/scenarios/flight.md#prerequisites) needs it.
It is probed and set up at each CONFIGURING; when it fails there, the IMU
goes on to MEASURING without it, its field empty, until the next
CONFIGURING tries it again.

The HMC5883L measures on its own, at 75 Hz; the backend reads it once
every `COMPASS_EVERY` samples, in the same step as the read of the
MPU-6050, and the data holds the last field read in between. A read of the
compass that fails empties the field of the data and keeps the IMU
MEASURING.

The values, constants for now:

| Constant            | Value        | Why                                                                        |
| ------------------- | ------------ | -------------------------------------------------------------------------- |
| Sample rate         | 1 kHz        | The rate of the control loop, which the MPU-6050 gives with its filter on. |
| Gyroscope range     | ±2000 °/s    | A 5-inch quad turns fast; the widest range.                                |
| Accelerometer range | ±16 g        | Vibrations and shocks of a quad.                                           |
| Filter of the MPU   | about 188 Hz | The widest band that keeps the 1 kHz rate.                                 |
| I2C speed           | 400 kHz      | Fast mode: a read of 14 bytes takes about 0.4 ms.                          |
| `COMPASS_EVERY`     | 13           | About 75 Hz at 1 kHz.                                                      |
| `WATCHDOG`          | 10 ms        | Ten samples missed: well past the jitter of a task.                        |
| `READ_FAILURES`     | 3            | One glitch on the bus is not a loss.                                       |
| `RETRY_DELAY`       | 100 ms       | A recovery felt at once when the GY-86 is plugged back.                    |
| `STEP_DEADLINE`     | 5 ms         | Ten times the longest step on the bus.                                     |

`WATCHDOG` is on the logical clock; `STEP_DEADLINE` and `RETRY_DELAY`, which
time the bus, are on the system clock.

## The interface

What the rest of the system sees of `imu`, through its manager
([CPP-19](../../../rules/coding-rules/cpp.md#cpp-19-one-manager-per-component)):
one model, the data of the IMU, handed to one listener.

The data of the IMU:

- the state, coarse: `STARTING` (probing or configuring), `MEASURING`,
  `LOST`; why it was lost is in the logs;
- the logical time of the sample, read at its data ready;
- the angular rate, in rad/s; the acceleration, in m/s²; the magnetic
  field, in µT. Each is a vector of three floats in a `std::optional`,
  empty when it was not measured: the IMU not MEASURING, or its read
  failed.

The axes are those of the MPU-6050, as printed on the GY-86; the compass
is given in the same axes. The axes of the drone come with the mounting of
the GY-86 and the calibration.

The listener is called from the task of `imu`, never from an interrupt:
at each sample while MEASURING, failed reads included, and once at each
change of the coarse state. Once lost, the IMU stays `LOST` to the
outside until it is MEASURING again: its retries do not show. A call is
short: it runs in the beat.

The backend, under the state machine, is an interface of its own: its
three steps, each answering once with a failure enum at `OK`; the data
ready; and, once a read answered `OK`, its values. What is proper to the
GY-86 is behind it; the state machine and the manager are the same for
every backend.

## What changes

A library `imu`, `cpp/lib/imu`:

- the manager and the state machine, generic, built on every node; the
  state machine takes events and answers actions, with no I/O, so that it
  is tested alone;
- the interface of the backend;
- the backend of the GY-86, portable: over the interface of the I2C bus
  and of the data ready pin, so that it builds and is tested on the
  laptop;
- in `stm32f405/`: the data ready on PA15 (EXTI15), and the task of
  `imu`, behind an interface as the driver of `datalink` is (CPP-10). Its
  priority: the highest below the clocks, `configMAX_PRIORITIES - 2`,
  shared with the receive task of the UART of `datalink`; which of the two
  goes first is decided with the control loop, when `imu` joins the
  program `flight-controller`.
- `tests/stm32f405/`: `imu-board-check`.

A library for the I2C bus, `cpp/lib/i2c`: an interface of the bus, a
transaction at a time, asynchronous, its end told from an interrupt; and
in `stm32f405/`, the driver of I2C1 with DMA, which frees the bus when a
device holds it (clock pulses on SCL, a STOP, a reset of the peripheral)
and aborts a transaction on demand. A library of drivers, not a
component, by the owner's choice: it has no responsibility of its own in
the drone, so no manager and no line in the logical components. The
program makes the bus, starts it, and gives it to the backend
([CPP-14](../../../rules/coding-rules/cpp.md#cpp-14-a-dependency-is-injected-by-reference));
a bus that does not start stops the program, as a manager that fails
does. A library of its own, as the bus is shared by design: `baro` will
use it.

The flight controller board: its interrupt vectors get the handlers of
I2C1, of its DMA streams and of EXTI15.

`imu-board-check`: `time`, `diag` on RTT, the I2C bus, then `imu` over
the backend of the GY-86; it logs each change of state with its reason, and ten times a
second the last data. Its `main` makes the bus and the backend in one
place, so that a later laptop variant swaps only them for the virtual
backend.

## Tests

Unit tests, on the laptop
([CPP-20](../../../rules/coding-rules/cpp.md#cpp-20-unit-tests-with-googletest)):

- the state machine, with a fake backend that fails the step the test
  asks, and the clock moved by the test: the way to MEASURING; each step
  failed or past its deadline leads to LOST; the retry; the watchdog; the
  failed reads in a row and those not in a row; the recovery; what the
  listener receives at each sample and each change;
- the backend of the GY-86, over a fake bus that plays the registers of
  the MPU-6050 and the HMC5883L: probing a wrong chip or a silent one;
  what configure writes; the raw values turned into rad/s, m/s² and µT; a
  failed compass read;
- what the I2C driver holds that is not the board, if any.

`imu-board-check`, by hand, on the bench, the GY-86 plugged, read on RTT:

- at rest: about 9.81 m/s² in norm, angular rates near 0, a field of 25
  to 65 µT in norm;
- the rate of the samples, about 1000 a second, and the samples failed;
- the GY-86 unplugged: LOST within `WATCHDOG` or `READ_FAILURES` reads,
  with its reason; plugged back: MEASURING again within about
  `RETRY_DELAY`, never a bus left blocked; many times in a row, and
  during a transfer;
- the stack left free in the task of `imu`.

## Risks

- The I2C of the STM32F4 with DMA has known pitfalls, in the end of a
  read and after a glitch: the recovery may need tuning on the bench.
- A loose INTA wire looks like a lost IMU: the reason logged, no data
  ready rather than no answer, tells them apart.
- A read takes about 40 % of the bus at 1 kHz: the barometer fits, but
  its transactions, and the compass, may delay a read of the MPU-6050.
  Measured once `baro` shares the bus.
- The task of `imu` will run the control loop: its time budget is not
  known yet.
- PA15 used as a data ready forbids JTAG, which the board does not use.

## Docs to update

- `docs/architecture/components/imu.md`, new: the code, the state machine,
  the interface of the backend, the variants (the GY-86 on the board, the
  virtual backend later), the task, the TBD of the system error, the
  rules not followed (a task of its own, as `time`), the risks.
- `docs/architecture/components/i2c.md`, new, beside the docs of the
  components though it is not one: the bus, its driver, its recovery.
- [hardware](../../hardware/hardware.md): INTA of the GY-86 on pin 2 of
  `sensor_board`, PA15, in the wiring and on the GY-86.
- [tests](../../process/tests.md): `imu-board-check`, and its manual test.

## Left to the builder

- The names of the classes and the files, within the rules.
- How the interrupts hand their events to the task: notification bits,
  atomics.
- The registers and their values, the INT of the MPU-6050 as a pulse or
  latched, and the setup of the HMC5883L.
- The DMA streams of I2C1, and the priorities of the interrupts under
  `configMAX_SYSCALL_INTERRUPT_PRIORITY`.
- Whether the writes of the I2C also use the DMA, or only the reads.
- The stack of the task of `imu`, measured.
- The vector of three floats: a model of `imu`, as no library has one.

## Calls made without the owner

1. The public state is coarse, `STARTING`, `MEASURING`, `LOST`; the reason
   of a loss is in the logs, not in the data.
2. A failed read gives the listener a sample with no values, the IMU
   still MEASURING, until `READ_FAILURES` in a row.
3. The units, rad/s, m/s² and µT, in the axes of the MPU-6050.
4. The values of the table: rate, ranges, filter, timings.
5. The compass through the bypass of the MPU-6050, not through its own
   I2C master; read in the step of the MPU-6050 every `COMPASS_EVERY`
   samples.
6. The watchdog on the logical clock; the deadlines and the retry on the
   system clock.
7. `init()` fails only on what a retry cannot mend; a missing IMU starts
   LOST.
8. The I2C bus serves a transaction at a time; its sharing is designed
   with `baro`.
9. A task of its own for `imu`, written as `datalink` writes its own
   until the active object is chosen.
10. A dedicated program, `imu-board-check`, which logs; `imu` is not in
    the program `flight-controller` yet.
11. A run of failures logged once as a warning, then in debug, then its
    end with a count.
12. Once lost, the IMU stays `LOST` to the outside until MEASURING again.
13. Freeing a blocked bus spins for about 100 µs, in PROBING only.
14. The task of `imu` shares the priority of the receive task of the UART
    of `datalink`.
