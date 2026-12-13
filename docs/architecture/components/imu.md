# imu <!-- omit from toc -->

Read by: anyone who uses the measurements of the IMU, who writes the
backend of another IMU, or who ports `imu` to a node.
Changed: when the realisation of `imu` changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
- [Variants](#variants)
- [Inside](#inside)
  - [The beat](#the-beat)
  - [The state machine](#the-state-machine)
  - [The public state](#the-public-state)
  - [The backend](#the-backend)
  - [The compass](#the-compass)
  - [The task](#the-task)
  - [The logs](#the-logs)
- [Debt](#debt)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)

## Code

[`cpp/lib/imu`](../../../cpp/lib/imu): the angular rates, the accelerations
and the magnetic field. A component uses it through `ImuManager`
([imu_manager.hpp](../../../cpp/lib/imu/include/imu/services/imu_manager.hpp)):
it is given a listener, `AbsImuListener`
([abs_imu_listener.hpp](../../../cpp/lib/imu/include/imu/services/abs_imu_listener.hpp)),
which receives one model, `ImuData`
([imu_data.hpp](../../../cpp/lib/imu/include/imu/models/imu_data.hpp)):

- the [public state](#the-public-state);
- the logical time of the sample, read at its data ready;
- the angular rate in rad/s, the acceleration in m/s² and the magnetic
  field in µT, each a vector of three floats in a `std::optional`, empty
  when it was not measured: the IMU is not `MEASURING`, or its read failed.

The axes are those of the MPU-6050, as printed on the GY-86 board; the
compass is given in the same axes.

The listener is called from the task of `imu`, never from an interrupt: at
each sample while `MEASURING`, the failed reads included, and once at each
change of the public state. A call is short: it runs in the beat.

`ImuManager::init()` returns `true` once its task and its data ready are set
up, whatever the chips answer. An IMU missing at power-up is `LOST`, then
tried again until it answers. It returns `false` only on what a retry cannot
mend: no task, or no data ready.

## Variants

`imu` is made of three layers, so that the IMU can change with nothing above
it changing:

- `ImuManager` and `ImuStateMachine`, generic, built on every node: they
  know no IMU, no register and no bus.
- A backend, behind `AbsImuBackend`
  ([abs_imu_backend.hpp](../../../cpp/lib/imu/include/imu/services/abs_imu_backend.hpp)):
  the chips of one IMU.
- A driver, behind `AbsImuDriver`
  ([abs_imu_driver.hpp](../../../cpp/lib/imu/include/imu/services/abs_imu_driver.hpp)):
  the task of `imu`, one per node.

| Backend       | What it is                                                                                                                                          |
| ------------- | --------------------------------------------------------------------------------------------------------------------------------------------------- |
| `Gy86Backend` | The [GY-86 board](../../hardware/hardware.md#gy-86-board): its MPU-6050 and its HMC5883L over [i2c](i2c.md), and its data ready pin. Portable code. |
| TBD           | The virtual backend, which plays the errors of the real one in simulation; blocked by the model of a drone for Gazebo, which does not exist yet.    |

On the flight controller board, the program gives `Gy86Backend` an
`I2c1Bus` and a `Pa15DataReady`, and the manager a `FreeRtosImuDriver`.
`Pa15DataReady` and `FreeRtosImuDriver` are the code of the board, in
`stm32f405/`; the rest builds on every node and is tested on the laptop.
The program makes and starts the bus before `imu`, and does not start
without it.

`imu` is not in the program `flight-controller` yet: it joins it once a
component uses it, `attitude-estimation`. It runs in its test program,
`imu-board-check`, described in [tests](../../process/tests.md#manual-tests).

## Inside

### The beat

The MPU-6050 says when a sample is ready on its INT pin, INTA on the GY-86
board. `imu` takes that as its beat: at each data ready it reads a sample
and gives it to its listener; the control loop, later, runs on that call.
What paces the loop is the sensor, not a timer.

1. INTA rises. The interrupt of the pin reads the logical time, which is
   the time of the sample, and wakes the task of `imu`.
2. The task asks the backend to read. The read runs on DMA and ends in an
   interrupt, which wakes the task again.
3. In the task, the state machine takes the result, and the manager calls
   the listener with the data.

The calls of the backend and of the countdowns only post their event and
wake the task up; the task feeds the events to the state machine and
applies the actions it answers.

A data ready that comes while a read still runs makes no second read: the
sample is counted as missed (`missedSamples()` of the manager), and the
watchdog is fed all the same.

### The state machine

`ImuStateMachine`
([imu_state_machine.hpp](../../../cpp/lib/imu/include/imu/services/imu_state_machine.hpp))
is pure: it takes events and answers actions, with no I/O, so that it is
tested alone. It alone holds the deadlines, the watchdog, the retries and
the recovery; the manager applies its actions.

```text
PROBING ──OK──> CONFIGURING ──OK──> MEASURING
   ^  │failed         │failed           │ no data ready for WATCHDOG,
   │  └─────> LOST <──┴─────────────────┘ or READ_FAILURES reads failed in a row
   └── after RETRY_DELAY ──┘
```

- **PROBING**: the backend frees the bus if it needs to, then checks that
  the MPU-6050 answers and is the one expected.
- **CONFIGURING**: the backend sets the chips up. A compass that fails here
  does not fail the step ([the compass](#the-compass)).
- **MEASURING**: each data ready makes a read. A read that fails gives the
  listener a sample with no values; `READ_FAILURES` in a row, or no data
  ready for `WATCHDOG`, and the IMU is lost.
- **LOST**: nothing is asked of the backend; after `RETRY_DELAY`, PROBING
  again.

Each step has a deadline, `STEP_DEADLINE`: a step that has not ended by then
failed, and the backend aborts it. The values are in
[imu_timings.hpp](../../../cpp/lib/imu/include/imu/constants/imu_timings.hpp).
`WATCHDOG` is on the logical clock, so that a paused or accelerated
simulation never fires it wrongly; `STEP_DEADLINE` and `RETRY_DELAY`, which
time the bus, are on the system clock
([time](time.md), [concepts](../concepts.md#time)).

The end of a step that was aborted, by its deadline or by the watchdog,
comes late sometimes: the manager drops it, so that it is never taken as
the end of the next step. A step that ends just as its deadline fires counts
if its end was posted first.

### The public state

The state told to the outside is coarse, and is not the state of the
drawing above: that is internal.

| Public state | Lasts                                                                                                                 |
| ------------ | --------------------------------------------------------------------------------------------------------------------- |
| `STARTING`   | From the start until the first data ready: probing, configuring, then waiting for it.                                 |
| `MEASURING`  | From a data ready that follows a good configure: samples are coming.                                                  |
| `LOST`       | From the loss until the first data ready after a retry. The retries do not show: the IMU stays `LOST` to the outside. |

A good configure enters the internal `MEASURING` and starts the watchdog,
but `MEASURING` is told only at the first data ready. A retry whose
configure ends OK but whose data ready never comes, as when INTA is loose
or not wired, is a failed retry of the run: the IMU stays `LOST`. A loose
INTA wire therefore looks like a lost IMU, and the [logs](#the-logs) tell
them apart: no data ready, rather than no answer.

Why the IMU was lost is in the logs, not in the data.

### The backend

`AbsImuBackend` offers three asynchronous steps, probe, configure and read,
and tells the data ready. Each step answers once with a `StepResult`
([step_result.hpp](../../../cpp/lib/imu/include/imu/types/step_result.hpp)):
`OK`, or a failure shared by every backend. A step ends in an interrupt, so
the backend never waits. The state machine chains the steps: the handling of
the errors is written once, and tested on the laptop with a fake backend that
fails the step a test asks. That fake is nearly the virtual backend.

What is proper to one IMU hides in its steps. For `Gy86Backend`
([gy86_backend.hpp](../../../cpp/lib/imu/include/imu/services/gy86_backend.hpp)):

- probe frees the bus, then reads `WHO_AM_I`, which must be the one of the
  MPU-6050;
- configure writes every register, whatever the chips hold: a GY-86 that was
  unplugged lost its power, so it is plugged back asleep, its registers at
  their defaults and its I2C bypass off. The registers and their values are
  in
  [gy86_backend.cpp](../../../cpp/lib/imu/src/services/gy86_backend.cpp);
- read gets the 14 bytes of the MPU-6050, then the compass when it is due.
  The raw bytes are kept by the interrupt of the end of each transfer; the
  values are converted in the task, by `measures()`.

A bus that answers `BUSY` to the start of a transfer fails the step with
`BUS_ERROR`. The step of the backend is set before the transfer starts: the
bus may tell its end before `start()` returns to its caller.

The sample rate, the ranges and the filter of the MPU-6050 are chosen in
the backend, as constants for now, until `params` exists. The sample rate
is the one of the control loop.

### The compass

The compass never holds the gyroscope back: no mode of
[flight](../../specs/scenarios/flight.md#prerequisites) needs it. The
HMC5883L is on the bus only once the I2C bypass of the MPU-6050 is enabled,
and measures on its own at a lower rate than the samples. The backend
reads it once every `COMPASS_EVERY` samples, in the same step as the read
of the MPU-6050; the data holds the last field read in between.

- It is probed and set up at each configure. When it fails there, the IMU
  goes on to `MEASURING` without it, its field empty, and the compass is
  not read until the next configure, which comes only after a loss.
- It is read only when its part of the last configure ended OK. A read of
  the compass that fails after a good configure empties the field of that
  sample, keeps the IMU `MEASURING`, and is retried at its cadence.

### The task

`imu` has a task of its own, `FreeRtosImuDriver`
([freertos_imu_driver.hpp](../../../cpp/lib/imu/include/imu/stm32f405/freertos_imu_driver.hpp)),
woken by a task notification. The active object is not chosen yet
([technology](../technology.md#choices)), so `imu` writes its own task for
now, as `datalink` does. Its priority is the highest below the clocks,
shared with the receive task of the UART of `datalink`; which of the two
goes first is decided with the control loop, when `imu` joins the program
`flight-controller`.

The data ready is `Pa15DataReady`
([pa15_data_ready.hpp](../../../cpp/lib/imu/include/imu/stm32f405/pa15_data_ready.hpp)):
INTA is wired to PA15, through the `sensor_board` connector
([wiring](../../hardware/hardware.md#wiring)). PA15 is JTDI at reset, free because the board is
debugged over SWD only. It is an input with a pull-down, so that an INTA
unplugged reads low and gives no storm of data readies; the line is the
EXTI line 15, on the rising edge.

The handler `EXTI15_10_IRQHandler` serves the lines 10 to 15 of EXTI. A later
user of a line from 10 to 14 must share it.

### The logs

The reads and the compass are checked at the rate of the samples, and the
board logs at debug by default: a line per failure would flood the link of
the logs. A run of the same failure is logged once as a warning, its next
ones in debug, and its end at info with how many failed
([CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected)).
As built, in
[imu_manager.cpp](../../../cpp/lib/imu/src/services/imu_manager.cpp):

| What                                | Logged                                                                                                       |
| ----------------------------------- | ------------------------------------------------------------------------------------------------------------ |
| The IMU is lost                     | One warning, with why: the step that failed and how, the failed reads in a row, or no data ready.            |
| A retry fails                       | In debug, with the number of the retry. A configure that ends OK but gets no data ready is one.              |
| `MEASURING` again after a loss      | One info, with the number of failed retries.                                                                 |
| A read fails without losing the IMU | A warning for the first one since `MEASURING` was told, nothing for the next ones.                           |
| The compass fails                   | A warning at the first failure, nothing while it lasts, an info at its return with the reads it was missing. |

Each failed read still reaches the listener, as a sample with no values.
What failed is named by `imuStepName()` and `stepResultName()`, and the state
by `imuStateName()`.

A loose or unwired INTA shows as `LOST` with the warning "no data ready",
then debug lines of failed retries that say the same, and never `MEASURING`.
An IMU that does not answer shows a probe that failed with its reason.

## Debt

- The system error of a lost IMU: raised where the IMU is lost, cleared where
  it is `MEASURING` again, each place marked by a `TBD` comment in
  `ImuManager`. TBD; blocked by the system errors of
  [diag](diag.md), which has none yet.
- The axes of the drone: the measurements are in the axes of the MPU-6050.
  TBD; blocked by the mounting of the GY-86 on the drone and by the
  calibration, itself a TBD of
  [logical components](../logical-components.md#components).
- The barometer on the same bus: the bus serves one transfer at a time, and
  its sharing is designed with `baro`.

## Rules not followed

- [CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected):
  the backend logs nothing: its steps end in interrupts, where nothing can
  be logged. It returns the failure of each step, and the manager, which
  detects it in the task, logs it.

## Risks

- A loose INTA wire looks like a lost IMU. The reason logged, no data ready
  rather than no answer, tells them apart.
- A read takes about 40 % of the bus at 1 kHz: the barometer fits, but its
  transfers, and the compass, may delay a read of the MPU-6050. To measure
  once `baro` shares the bus.
- The task of `imu` will run the control loop: its time budget is not known
  yet.
- PA15 used as a data ready forbids JTAG, which the board does not use.
- The pitfalls of the I2C of the STM32F4, in the end of a read and after a
  glitch, are those of [i2c](i2c.md#risks).
