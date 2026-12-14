# Design: baro, the barometer on the shared bus <!-- omit from toc -->

Read by: whoever plans or builds `baro` and the sharing of the I2C bus,
and the owner who approves it.
Changed: while this step is designed, after the owner's approval. A work
document: the lasting design goes to the docs of
[Docs to update](#docs-to-update).

## Table of contents <!-- omit from toc -->

- [Intent](#intent)
- [Goals, non-goals, anti-goals](#goals-non-goals-anti-goals)
- [Constraints](#constraints)
- [Approaches](#approaches)
  - [The sharing of the bus](#the-sharing-of-the-bus)
  - [The state machine](#the-state-machine)
- [The shared bus](#the-shared-bus)
- [The behaviour of baro](#the-behaviour-of-baro)
  - [The BMP581](#the-bmp581)
- [The interface](#the-interface)
- [What changes](#what-changes)
- [baro-board-check](#baro-board-check)
- [Tests](#tests)
- [Risks](#risks)
- [Docs to update](#docs-to-update)
- [Left to the builder](#left-to-the-builder)
- [Calls made without the owner](#calls-made-without-the-owner)

## Intent

`baro` gives the pressure
([logical components](../../architecture/logical-components.md#components)),
from the [BMP581](../../hardware/hardware.md#barometer) on its Adafruit
breakout. Nothing of it exists yet. The BMP581 is on I2C1, the bus of the
GY-86 that [imu](../../architecture/components/imu.md) reads at 1 kHz.

What the owner wants:

- `baro` built tonight, on a branch stacked on `feat/imu`, by following the
  model of `imu`, so that it is tested tomorrow on the bench, the same day
  as `imu`;
- the bus shared by `imu` and `baro`, which
  [i2c](../../architecture/components/i2c.md) left to be designed with
  `baro`.

What the owner decided:

1. The bus is shared through an arbiter in `i2c`: each user has its own
   access to the bus, with the interface of the bus. A transfer that finds
   the bus taken waits for its turn instead of failing.
2. No guard that keeps a read of `baro` from the moment just before a read
   of the MPU-6050: the delay it costs `imu` is measured on the bench first.
3. The state machine of `imu` is copied into `baro`, not made common to
   both: `imu` does not change while its fixes land on `feat/imu`. Making
   them one is a debt.
4. The test program of the board runs `baro` and `imu` together, on the
   shared bus: it is the test of the sharing.
5. The barometer is wired on the bench, on the I2C pins of `sensor_board`.

## Goals, non-goals, anti-goals

Goals:

- `baro` measures on the flight controller board, 50 times a second: the
  pressure, and the temperature of the BMP581.
- A state machine copied from `imu`: start (probe, configure), measure,
  loss, recovery.
- The backend of the BMP581, over the interface of the I2C bus.
- The arbiter of the bus, in `i2c`, unit tested on the laptop.
- A test program of the board, `baro-board-check`, that runs `imu` and
  `baro` on the shared bus, and shows what the sharing costs `imu`.
- The docs of what is added or changed ([Docs to update](#docs-to-update)).

Non-goals:

- A state machine common to `imu` and `baro`: a debt, once `feat/imu` is
  merged.
- The guard before the read of the MPU-6050 (decision 2).
- The barometer on a bus of its own: I2C2 on PB10 and PB11, the `uart3`
  connector, is possible on this board. It is left for later, if the bench
  or the safety of a flight asks for it.
- The altitude: computed from the pressure by `attitude-estimation`.
- The INT pin of the BMP581: not wired; `baro` reads on a timer.
- As for `imu`: the virtual backend, the calibration, the system error of a
  lost barometer (a `TBD` comment marks its places), the values as
  parameters, and `baro` in the program `flight-controller`.

Anti-goals:

- A change to the code of `imu`, or to `I2c1Bus`: their fixes still land on
  `feat/imu`.
- A read of the MPU-6050 that fails because `baro` uses the bus: the
  `BUSY` of the bus never reaches the backend of the GY-86.
- An abort or a recovery of the bus by one user that ends the transfer of
  the other.
- As for `imu`: the listener called from an interrupt, a state that waits
  for ever, an allocation once started
  ([CPP-7](../../../rules/coding-rules/cpp.md#cpp-7-no-dynamic-allocation-on-a-board-once-started)).

## Constraints

- The contract of the bus, `AbsI2cBus`
  ([abs_i2c_bus.hpp](../../../cpp/lib/i2c/include/i2c/services/abs_i2c_bus.hpp)):
  one transfer at a time, `BUSY` while one runs, one listener per transfer,
  its end never told from within `start()` but maybe before `start()`
  returns; `abort()` and `recover()` act on whatever transfer runs.
- `Gy86Backend` fails its step with `BUS_ERROR` when the bus answers
  `BUSY` to the read of the MPU-6050, so three reads in a row that find the
  bus taken lose the IMU; a read of the compass that finds it taken only
  loses the field. Its probe calls `recover()` at each try, and a step past
  its deadline calls `abort()`.
- The interrupts of the bus have the priority of the most urgent that may
  call FreeRTOS, and start the next transfer of a step from the listener;
  `start()` is called from the tasks of the users and from those
  interrupts.
- The time on the bus, at 400 kHz: a read of the BMP581, 6 bytes, takes
  about 0.2 ms; a read of the MPU-6050 about 0.4 ms each millisecond, and
  the compass about 0.2 ms once in 13.
- The BMP581, as found in the Bosch BMP5 Sensor API, the drivers of
  ArduPilot and of Zephyr, and the guide of Adafruit; its datasheet could
  not be read:
  - address `0x47` as the breakout is delivered, `0x46` with its `addr`
    jumper closed; the bench showed `0x47`
    ([hardware](../../hardware/hardware.md#barometer));
  - `CHIP_ID` (`0x01`) is `0x50` for the BMP581, as ArduPilot checks it;
    `0x51` is the other value of the family in the Bosch API;
  - `STATUS` (`0x28`): `NVM_RDY` (`0x02`) set and `NVM_ERR` (`0x04`) clear
    once the chip is ready, as ArduPilot and Zephyr check it. On the bench,
    the chip just powered reads `0x01` until a soft reset, `CMD` (`0x7E`)
    written `0xB6`, which Zephyr writes before it checks;
  - the temperature then the pressure, 6 bytes from `0x1D`: the temperature
    a signed 24-bit value in 1/65536 °C, the pressure an unsigned one in
    1/64 Pa; bytes `0x7F 0x7F 0x7F` are a value not measured, which
    ArduPilot drops;
  - `OSR_CONFIG` (`0x36`), `ODR_CONFIG` (`0x37`) and `DSP_IIR` (`0x31`); the
    IIR filter is written in standby only.
- A low layer has no thread, a high layer has its own
  ([ADR-0002](../../decisions/0002-freertos-on-the-flight-controller.md));
  drivers by hand over CMSIS and LL
  ([ADR-0003](../../decisions/0003-cmsis-and-ll-drivers-on-the-stm32.md)).
- What must go faster in an accelerated simulation is on the logical clock,
  a timeout on a communication on the system clock
  ([concepts](../../architecture/concepts.md#time)); a periodic call of
  `time` is made in the task of its clock, and only posts
  ([time](../../architecture/components/time.md#inside)).
- The rules of [cpp](../../../rules/coding-rules/cpp.md), as for `imu`.

## Approaches

### The sharing of the bus

- **An arbiter in `i2c`, with an access per user.** Chosen by the owner.
  Each user is given its own access, an `AbsI2cBus`: a transfer that finds
  the bus taken waits, and starts when the bus is free; `abort()` and
  `recover()` touch only the transfer of their user. Neither `I2c1Bus` nor
  `Gy86Backend` changes, and the arbiter is portable, tested on the laptop.
  Its cost: a read of `baro` that runs when INTA rises delays the read of
  the MPU-6050 by about 0.2 ms; and a device that holds the bus fails the
  other one too.
- **The same, with a guard before the read of the MPU-6050.** `baro` reads
  only just after a read of the IMU, and alone when the IMU is lost. No
  delay for `imu`, but more code and more risk tonight: not now
  (decision 2).
- **The barometer on I2C2, on the `uart3` connector.** Each sensor on its
  bus: no sharing at all. It needs the barometer rewired, a driver of I2C2,
  copied from `I2c1Bus` or made from it while its fixes land on `feat/imu`,
  and the `uart3` connector taken from the RC receiver. Not now.
- **A queue inside `I2c1Bus`.** Tested on the board only, and a change to
  the driver of `feat/imu`. Not chosen.

### The state machine

- **A copy of the one of `imu`.** Chosen by the owner: `imu` does not
  change. Its cost: two machines nearly alike, until they are made one.
- **One state machine for every sensor.** Not now: it reshapes
  `cpp/lib/imu` while its fixes land on `feat/imu`.

## The shared bus

`SharedI2cBus` holds the bus of the board; each user is given a port, an
`AbsI2cBus` of its own, as it was given the bus. The program makes the
arbiter and its ports, and gives a port to each backend.

- **start()**: one transfer at a time per port: a second one answers
  `BUSY`, as the contract of the bus says. When the bus is free, the
  transfer starts at once. When the transfer of another port runs, it
  waits, and `start()` answers `OK`; it starts once the bus is free, from
  the interrupt of the end of the transfer before.
- **The end of a transfer**: its listener is told first, so that a step
  that chains its transfers keeps the bus; then a transfer that waits
  starts. When several wait, the first port made goes first: the program
  makes the port of `imu` first.
- **abort()**: a transfer of its port that waits is dropped; one that runs
  is aborted on the bus. A transfer of another port is never touched. Once
  `abort()` returns, the listener is not called for its transfer, as the
  contract says.
- **recover()**: a transfer of its port that runs is ended first, as the
  contract says. When no transfer of another port runs or waits, it holds
  the bus, the transfers started meanwhile waiting, and recovers it. When
  the bus serves another port, it does nothing and answers `OK`: the
  transfer that runs ends in a failure if a device holds the bus, and the
  next probe recovers it.
- The state of the arbiter is shared by the tasks of the users and by the
  interrupts of the bus: a critical section guards it, given to the
  arbiter, so that it stays portable. On the board, it masks the interrupts
  up to the priority of FreeRTOS, `BASEPRI`, as `I2c1Bus` does; in the unit
  tests, a fake. The arbiter never calls `abort()` or `recover()` of the
  bus inside its critical section, as they spin up to about 100 µs; it
  calls `start()` of the bus inside it, so that no task slips between the
  choice of a transfer and its start.
- What a transfer that waits costs `imu`: when INTA rises during a read of
  `baro`, the read of the MPU-6050 starts at most about 0.2 ms late, once
  in 20 samples. No sample is lost: 0.2 + 0.4 + 0.2 ms for the compass,
  0.8 ms, is less than the millisecond between two samples. The time of the
  sample does not change: it is read at INTA. `baro-board-check` measures
  the delay.
- A device that holds the bus fails both sensors: both are lost, both
  probe, and a probe recovers the bus once the other sensor does not use
  it.

## The behaviour of baro

`baro` is `imu` copied, with these differences:

- **The beat** is a periodic call of `time`, `READ_PERIOD`, on the logical
  clock, as the beat of the flight it is: no INT is wired. At each call, the
  task of `baro` reads, if the machine is measuring. The logical time when
  the task of `baro` takes the read due is the time of the sample. A call
  that comes while the read still runs makes no second read: the sample is
  counted as missed.
- **No watchdog**: the timer is the beat. A barometer that stops answering
  shows as failed reads.
- **The states**: as those of `imu`: PROBING, CONFIGURING, MEASURING,
  LOST, each step with its `STEP_DEADLINE`, the retry after `RETRY_DELAY`.
  `READ_FAILURES` failed reads in a row lose the barometer.
- **The public state**: `STARTING`, `MEASURING`, `LOST`. `MEASURING` is
  told at the first read that ends OK after a configure, the evidence that
  the chip measures, as the first data ready is for `imu`. Until then, the
  failed reads are not told to the listener, and count towards
  `READ_FAILURES`: a retry whose reads all fail stays `LOST` to the
  outside.
- **The listener** is called from the task of `baro`, at each read while
  `MEASURING`, the failed ones included, except the read that loses the
  barometer, which gives none, as for `imu`; and once at each change of the
  public state. At the first read that ends OK, the change to `MEASURING`
  is told first, then the sample.
- **The logs**: as those of `imu`, without the compass: the loss with its
  reason, the failed retries in debug, `MEASURING` again with their count,
  the first failed read since `MEASURING`.
- **The task**: `baro` has its own, as `imu`, at the priority just below
  the one of `imu`.

The values, constants for now:

| Constant        | Value  | Why                                                                     |
| --------------- | ------ | ----------------------------------------------------------------------- |
| `READ_PERIOD`   | 20 ms  | 50 Hz: the rate of ArduPilot for this chip, and enough for an altitude. |
| `READ_FAILURES` | 5      | 100 ms: the first sample after a configure may take up to a period.     |
| `RETRY_DELAY`   | 100 ms | As `imu`: a recovery felt at once when the barometer is plugged back.   |
| `STEP_DEADLINE` | 5 ms   | As `imu`: far longer than the longest step, 4 transfers.                |

`READ_PERIOD` is on the logical clock; `STEP_DEADLINE` and `RETRY_DELAY`,
which time the bus, are on the system clock.

### The BMP581

- **probe**: the bus recovered if it needs it; then `CHIP_ID` read at
  `0x47`, and at `0x46` when `0x47` does not answer. `0x50` or `0x51` is the
  chip, another value is a wrong device. Then `STATUS`: the NVM ready and
  without error, else the chip is not ready, and the probe writes it a soft
  reset, so that the next probe finds it ready. The address that answered is
  kept for the steps that follow, and the program can read it.
- **configure**: every register written, whatever the chip holds, as the
  backend of the GY-86 does: `ODR_CONFIG` to standby, deep standby off;
  `DSP_IIR` to bypass, the IIR filter off, as the filtering is the job of
  `attitude-estimation`; `OSR_CONFIG` with the pressure on, its
  oversampling ×64 and the one of the temperature ×4; `ODR_CONFIG` to the
  normal mode at 50 Hz, deep standby off. The oversampling and the rate
  are those of ArduPilot. One transfer per register. No wait between the
  standby and the normal mode, as ArduPilot: a chip still configured gets
  the values it holds, and one that was reset starts in standby.
- **read**: the 6 bytes from `0x1D`; the conversion in the task. A
  temperature or a pressure that reads `0x7F 0x7F 0x7F` fails the read: the
  chip was reset, or has not measured yet. That shows for the
  first reads after a configure, or after a reset quicker than
  `READ_FAILURES` reads. A barometer unplugged ends its reads `NO_ANSWER` (or
  `BUS_ERROR`) and is lost within `READ_FAILURES` reads; plugged back, a
  retry's probe finds it and configures it.

The results of a step are those of `imu`, plus two: the chip is not ready,
its NVM; the chip holds no measurement.

## The interface

What the rest of the system sees of `baro`, through its manager: one
model, the data of the barometer, given to one listener.

- the public state;
- the logical time of the sample: when the task of `baro` takes the read due;
- the pressure in Pa and the temperature in °C, each a `float` in a
  `std::optional`, empty when not measured: the barometer not `MEASURING`,
  or its read failed.

`BaroManager::init()` returns `true` once its task and its timer run,
whatever the chip answers; a barometer missing at power-up is `LOST`, and
tried again until it answers. It returns `false` only on what a retry
cannot mend: no task.

## What changes

In `cpp/lib/i2c`, new files only, and their lines in its `CMakeLists.txt`:

- the arbiter, its port and the interface of its critical section,
  portable, with their unit tests and a fake bus;
- in `stm32f405/`: the critical section of the board, by `BASEPRI`.

`AbsI2cBus`, `I2c1Bus` and the rest of `i2c` do not change.

A library `baro`, `cpp/lib/baro`, laid out as `imu`:

- the manager and the state machine, generic, built on every node; the
  state machine pure;
- the interfaces of the backend, of the driver and of the listener;
- the backend of the BMP581, portable, over `AbsI2cBus`;
- in `stm32f405/`: the task of `baro`;
- `tests/`: the unit tests and their doubles;
- `tests/stm32f405/`: `baro-board-check`.

Nothing in the code of `cpp/lib/imu`. No new interrupt vector: those of
I2C1, of its DMA and of EXTI15 are there already.

What this branch touches that `feat/imu` holds, to rebase it later:
`cpp/lib/i2c/CMakeLists.txt` (lines added), `cpp/CMakeLists.txt` (one
line, the library `baro`), and the docs of `i2c` and `imu` and of
[tests](../../process/tests.md) (their lines on the sharing, and a manual
test added).

## baro-board-check

`time`, `diag` on RTT, `I2c1Bus`, the arbiter and its two ports, then `imu`
over `Gy86Backend` on the first port, and `baro` over the backend of the
BMP581 on the second, as `imu-board-check` makes `imu`. It logs:

- each change of state of `imu` and of `baro`;
- `baro`, once a second: the pressure, the temperature, the samples
  without values, the samples missed, the address of the chip, the stack
  left in its task;
- `imu`, once a second: the rate of the samples, the samples without
  values, the samples missed, the stack left in its task, and the longest
  delay over that second between the data ready and the call of the
  listener: what the sharing costs `imu`.

The delay is measured on the system clock, as a duration is never
computed from times of the logical clock
([CPP-22](../../../rules/coding-rules/cpp.md#cpp-22-the-logical-time-is-never-compared-by-hand)):
the program wraps the data ready pin of the GY-86 in a pin of its own,
which keeps the system time of each data ready before it passes it on, and
the listener of `imu` compares it with the system time of its call.
Nothing of `imu` changes.

The delay with `baro` reading is compared with the delay once the
barometer is unplugged, while `baro` only probes it.

## Tests

Unit tests, on the laptop
([CPP-20](../../../rules/coding-rules/cpp.md#cpp-20-unit-tests-with-googletest)):

- the arbiter, over a fake bus whose end of transfer the test tells: a
  transfer on a free bus starts at once; one that finds the bus taken waits
  and starts at the end of the other, its own end told later; a second
  transfer of a port answers `BUSY`; a transfer chained from a listener
  goes before one that waits; the order of the ports; `abort()` of a
  transfer that waits, of one that runs, of one whose end comes during the
  abort, never touching the other port; `recover()` on a free bus, while
  another port runs or waits, and with its own transfer running;
- the state machine of `baro`, as the one of `imu` is tested: the way to
  `MEASURING` and its first read OK; each step failed or past its deadline;
  the retry; the failed reads in a row and not in a row; the recovery; a
  read asked while one runs;
- the manager, with a fake backend, a driver run by hand and the clocks
  moved by the test: what the listener receives, and the logs;
- the backend of the BMP581, over a fake bus that plays its registers: the
  probe at `0x47`, at `0x46`, of a wrong chip, of a silent one, of a chip
  not ready; what configure writes; the raw values turned into Pa and °C,
  negative temperatures included; a read of `0x7F`.

`baro-board-check`, by hand, on the bench, the GY-86 and the barometer
plugged:

- at rest: a pressure that matches the weather and the height of the bench,
  about 95 to 103 kPa, steady to a few Pa; a temperature of the room;
  about 50 samples a second, none missed;
- `imu`: about 1000 samples a second, none missed, none without values
  because of the sharing; the longest delay, with the barometer plugged
  and unplugged;
- the barometer unplugged: `baro` `LOST` within `READ_FAILURES` reads, with
  its reason, `imu` still `MEASURING`; plugged back: `MEASURING` within
  about `RETRY_DELAY`;
- the GY-86 unplugged and plugged back: `imu` lost and back as in
  `imu-board-check`; `baro` back too if the bus was held;
- the address of the barometer, which closes the TBD of
  [hardware](../../hardware/hardware.md#barometer).

## Risks

- The arbiter is new code shared by tasks and interrupts. Its unit tests
  check its rules, not the timing of the interrupts: the bench does.
- The settings of the BMP581 come from ArduPilot and from the Bosch API,
  not from its datasheet, which could not be read: the oversampling at
  50 Hz, the absence of a wait after the standby, the `CHIP_ID`.
- A read every 20 ms of a chip that measures every 20 ms, with no data
  ready: a sample is sometimes read twice, or skipped.
- A device that holds the bus fails both sensors.
- A read of `baro` delays a read of the MPU-6050 by up to about 0.2 ms; a
  configure of `baro` by a little more, at its start and after its losses.
- The task of `baro` adds its stack to the RAM of the board.

## Docs to update

- `docs/architecture/components/baro.md`, new: the code, the beat, the
  state machine as it differs from the one of `imu`, the backend of the
  BMP581, the task, the logs, the debt (one machine for both), the risks.
- `docs/architecture/components/i2c.md`: the shared bus, its arbiter and
  its ports, in place of "designed with `baro`"; the variants; the risks.
- `docs/architecture/components/imu.md`: its debt on the barometer and its
  risk on the sharing, as they now stand.
- [tests](../../process/tests.md): `baro-board-check`, and its manual
  test.
- [hardware](../../hardware/hardware.md): unchanged until the bench gives
  the address.

## Left to the builder

- The names of the classes and of the files, within the rules.
- How the ports are made and ordered, and how many the arbiter holds at
  most.
- The shape of the interface of the critical section, and where it lives
  in `i2c`.
- How the arbiter keeps a transfer that waits, and what it does if the bus
  ever refuses a transfer it starts.
- The stack and the exact priority of the task of `baro`.
- The values of the registers, within [The BMP581](#the-bmp581).

## Calls made without the owner

1. A read every 20 ms, on a timer of the logical clock, as no INT is wired.
2. The temperature given beside the pressure: it comes in the same read.
3. The units, Pa and °C, as `float`.
4. `MEASURING` told at the first read that ends OK after a configure.
5. No watchdog for `baro`; `READ_FAILURES` 5 rather than 3.
6. The settings of the BMP581 of ArduPilot: oversampling ×64 for the
   pressure, ×4 for the temperature, 50 Hz, normal mode; the IIR filter
   off; no wait after the standby.
7. The probe tries `0x47`, then `0x46`; it accepts `0x50` and `0x51`.
8. A read of `0x7F 0x7F 0x7F` fails: it is how a reset chip is seen.
9. A task of its own for `baro`, just below the priority of `imu`.
10. When several transfers wait, the first port made goes first; a
    transfer chained from a listener goes before them.
11. `recover()` through a port does nothing, and answers `OK`, while the
    bus serves another port.
12. The critical section of the arbiter given to it, so that it stays
    portable and tested on the laptop.
13. `baro-board-check` logs the longest delay of `imu` between its data
    ready and its listener, to measure the sharing, on the system clock,
    through a pin of its own around the data ready pin of the GY-86.
14. At the first read that ends OK, the change to `MEASURING` is told
    before the sample; the read that loses the barometer gives no sample,
    as for `imu`.
