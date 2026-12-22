# imu <!-- omit from toc -->

Read by: anyone who uses the measurements of the IMU, who writes the
backend of another IMU, or who ports `imu` to a node.
Changed: when the realisation of `imu` changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
  - [The axes](#the-axes)
- [Variants](#variants)
- [Inside](#inside)
  - [The beat](#the-beat)
  - [The state machine](#the-state-machine)
  - [The public state](#the-public-state)
  - [The backend](#the-backend)
  - [The compass](#the-compass)
  - [The correction](#the-correction)
  - [The active object](#the-active-object)
  - [The telemetry](#the-telemetry)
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
which receives two models, each by a call of its own, and an `ImuConfig`
([imu_config.hpp](../../../cpp/lib/imu/include/imu/models/imu_config.hpp)), what
[the correction](#the-correction) applies.

`ImuData`
([imu_data.hpp](../../../cpp/lib/imu/include/imu/models/imu_data.hpp)), at
each sample:

- the [public state](#the-public-state);
- the logical time of the sample, read at its data ready;
- the angular rate in rad/s and the acceleration in m/s², each a vector of
  three floats in a `std::optional`, empty when it was not measured: the IMU
  is not `MEASURING`, or its read failed.

`CompassData`
([compass_data.hpp](../../../cpp/lib/imu/include/imu/models/compass_data.hpp)),
at each turn of [the compass](#the-compass), slower than the samples:

- the state of the compass;
- the logical time of the sample whose step read it;
- the magnetic field in µT, a vector in a `std::optional`.

A field is told once: the compass has a call of its own because a field copied
in each sample would be taken for a new measure at each one.

The three measures are calibrated, in the [axes of the drone](#the-axes).

When the listener is called, and why a call is short, is the contract of
`AbsImuListener`, in
[abs_imu_listener.hpp](../../../cpp/lib/imu/include/imu/services/abs_imu_listener.hpp).

`ImuManager::init()` posts the start to its
[active object](#the-active-object), then sets the data ready up, and returns
`true` once it is, whatever the chips answer. An IMU missing at power-up is
`LOST`, then tried again until it answers. It returns `false` only on what a
retry cannot mend: no data ready, or an `ImuConfig` that is not valid.

### The axes

| Axes of   | X       | Y     | Z  |
| --------- | ------- | ----- | -- |
| The drone | Forward | Left  | Up |
| The room  | East    | North | Up |

North is magnetic, the one the compass sees. Both are the axes of Gazebo.

The **orientation** of the drone is a unit quaternion that turns a vector from
the axes of the drone to those of the room. The one that turns nothing is the
drone level, its nose to the east.

## Variants

`imu` is made of two layers, so that the IMU can change with nothing above
it changing:

- `ImuManager` and `ImuStateMachine`, generic, built on every node: they
  know no IMU, no register and no bus.
- A backend, behind `AbsImuBackend`
  ([abs_imu_backend.hpp](../../../cpp/lib/imu/include/imu/services/abs_imu_backend.hpp)):
  the chips of one IMU.

What differs between the nodes is given by the program: the thread of
`imu`, an [active object](#the-active-object), and the timer managers of
its two clocks, `time::Clocks` ([time](time.md)).

| Backend         | What it is                                                                                                                                          |
| --------------- | --------------------------------------------------------------------------------------------------------------------------------------------------- |
| `Gy86Backend`   | The [GY-86 board](../../hardware/hardware.md#gy-86-board): its MPU-6050 and its HMC5883L over [i2c](i2c.md), and its data ready pin. Portable code. |
| `SimImuBackend` | The IMU and the compass of a simulated drone, in [sim](sim.md#the-simulated-sensors). It never fails.                                               |

On the flight controller board, the program `flight-controller` gives
`Gy86Backend` a port of the [shared bus](i2c.md#the-shared-bus) and a
`Pa15DataReady`, and the manager an `act::ao::ActiveObject`, the timer
manager of the board, for both clocks, and `DRONE_IMU_CONFIG`.
`Pa15DataReady` and `DRONE_IMU_CONFIG` are the code of the board, in
`stm32f405/`; the rest builds on every node and is tested on the laptop.
The program makes and starts the bus before `imu`, and starts no sensor
without it.

In simulation, it gives the manager a queue of [the step](sim.md#the-step),
and an `ImuConfig` with no value: Gazebo gives the measures in the axes of the
drone.

The test programs of `imu` are `imu-board-check` on the board, and
`attitude-sim-check` in simulation, both described in
[tests](../../process/tests.md#manual-tests).

## Inside

### The beat

The MPU-6050 says when a sample is ready on its INT pin, INTA on the GY-86
board. `imu` takes that as its beat: at each data ready it reads a sample
and gives it to its listener. That call wakes the control loop, which runs in
the thread of [attitude](attitude.md#the-loop), not in the call. What paces
the loop is the sensor, not a timer.

1. INTA rises. The interrupt of the pin reads the logical time, which is
   the time of the sample, and posts a data ready to the active object of
   `imu`.
2. Its thread asks the backend to read. The read runs on DMA and ends in an
   interrupt, which posts the end of the step.
3. In the thread, the state machine takes the result, and the manager calls
   the listener with the data.

The interrupts of the backend, the calls of the timers and `init()` only
post their event; the thread of the object feeds the events to the state
machine, in the order they came, and applies the actions it answers.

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
- **MEASURING**: each data ready makes a read. `READ_FAILURES` reads failed
  in a row, or no data ready for `WATCHDOG`, and the IMU is lost. What the
  listener gets of each read is in
  [abs_imu_listener.hpp](../../../cpp/lib/imu/include/imu/services/abs_imu_listener.hpp).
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
the end of the next step. The end carries the number of its step, which
moves on at each step and at each abort. A call of a timer stopped or started
again since is dropped too: it carries the number of its start, which is no
longer current. So a step that ends just as its deadline fires counts if its
end was posted first, and a data ready posted just before the call of the
watchdog feeds it, and keeps the IMU `MEASURING`.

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
or not wired, is a failed retry of the run: the IMU stays `LOST`
([risks](#risks)).

Why the IMU was lost is in the logs, not in the data.

### The backend

`AbsImuBackend` offers three asynchronous steps, probe, configure and read,
and tells the data ready. Each step answers once with a `StepResult`
([step_result.hpp](../../../cpp/lib/imu/include/imu/types/step_result.hpp)):
`OK`, or a failure shared by every backend. A step ends in an interrupt, so
the backend never waits. The state machine chains the steps: the handling of
the errors is written once, and tested on the laptop with a fake backend that
fails the step a test asks.

What is proper to one IMU hides in its steps. For `Gy86Backend`
([gy86_backend.hpp](../../../cpp/lib/imu/include/imu/services/gy86_backend.hpp)):

- probe frees the bus, then reads `WHO_AM_I`, which must be the one of the
  MPU-6050;
- configure writes every register, whatever the chips hold, as a GY-86
  plugged back needs ([hardware](../../hardware/hardware.md#gy-86-board)).
  The registers and their values are in
  [gy86_backend.cpp](../../../cpp/lib/imu/src/services/gy86_backend.cpp);
- read gets the 14 bytes of the MPU-6050, then the compass when it is due.
  The raw bytes are kept by the interrupt of the end of each transfer; the
  values are converted in the thread of `imu`, by `measures()` and
  `magneticField()`. `isCompassTurn()` tells the manager that the read was a
  turn of the compass.

A bus that answers `BUSY` to the start of a transfer fails the step with
`BUS_ERROR`, but for the read of the compass chained after a read: that is a
failure of the compass, and the sample of the MPU-6050 is kept. The step of
the backend is set before the transfer starts, as the contract of the bus
asks
([abs_i2c_bus.hpp](../../../cpp/lib/i2c/include/i2c/services/abs_i2c_bus.hpp)).

The sample rate, the ranges and the filter of the MPU-6050 are chosen in
the backend, as constants for now, until `params` exists. The sample rate
is the one of the control loop.

### The compass

The compass never holds the gyroscope back: no mode of
[flight](../../specs/scenarios/flight.md#prerequisites) needs it. The
HMC5883L is on the bus only once the I2C bypass of the MPU-6050 is enabled,
and measures on its own, at 75 Hz. It has its turns, counted in reads of the
MPU-6050 that ended OK, and is read in the same step as the MPU-6050, after it:

- one every `COMPASS_EVERY` reads, 71.4 Hz: slower than it measures, so that
  a measure is not read twice, at the cost of about four measures a second
  never read;
- the first one `COMPASS_FIRST_READ` reads after a configure, 42 ms: its first
  measure is ready two periods, 26.7 ms, after it is set up.

Both are in
[gy86_backend.hpp](../../../cpp/lib/imu/include/imu/services/gy86_backend.hpp).

At each turn, the listener gets a `CompassData`, just after the sample of the
step, whether the compass answered or not, so that a compass that gives nothing
is seen without a timeout. Its state,
[`CompassState`](../../../cpp/lib/imu/include/imu/types/compass_state.hpp), says
why a field is empty:

| At this turn                             | State       | Field |
| ---------------------------------------- | ----------- | ----- |
| The compass was read                     | `MEASURING` | Given |
| The compass was read, an axis overflowed | `MEASURING` | Empty |
| The read of the compass failed           | `LOST`      | Empty |
| The compass failed at the last configure | `LOST`      | Empty |

- It is probed and set up at each configure. When it fails there, the IMU
  goes on to `MEASURING` without it, and the compass is not read until the next
  configure, which comes only after a loss.
- A read of the compass that fails after a good configure keeps the IMU
  `MEASURING`, and the compass is read again at its next turn.
- While the IMU is not `MEASURING`, the compass has no turn: the state of the
  IMU tells it.

### The correction

A backend gives its measures as its chips do, the three in the same axes, those
of the sensors. `ImuCorrection`
([imu_correction.hpp](../../../cpp/lib/imu/include/imu/services/imu_correction.hpp))
turns each into a measure of the drone, just before the manager tells it, so that
no backend has to:

1. the calibration of its sensor, along each axis of the sensor: the offset is
   taken off, then the scale multiplies;
2. the mounting: which axis of the sensors points forward, to the left and up;
3. the level: the smallest turn that puts up, as the accelerometer saw it with
   the drone level, on Z. A board is never fixed quite flat, and a tilt of 1° left
   there would make the drone drift.

The last two are one matrix, made once. An `ImuConfig` with no value corrects and
turns nothing. One that is not valid, as a mounting that is a mirror, does not
start, and a `static_assert` keeps that of the drone from building.

`DRONE_IMU_CONFIG`
([drone_imu_config.hpp](../../../cpp/lib/imu/include/imu/stm32f405/drone_imu_config.hpp))
is the [mounting](../../hardware/hardware.md#gy-86-board) of the drone, and the
calibration of its GY-86, which one command finds
([setup](../../process/setup.md#calibrate-the-imu)). A scale and an offset per
axis are enough: the axes of the sensors are taken as square, and the compass as
seeing no iron that turns its field.

The compass of the GY-86 has the axes of its MPU-6050: the fixed matrix that
turns one into the other, in `Gy86Backend`
([gy86_backend.cpp](../../../cpp/lib/imu/src/services/gy86_backend.cpp)), is the
identity.

### The active object

`imu` runs in the thread of an active object of `act_ao`, which the program
owns, and starts once `init()` succeeded: the manager is given it as an
`act::ao::AbsActiveObject<ImuEvent>`, of which it is the handler. The
events, `ImuEvent`
([imu_event.hpp](../../../cpp/lib/imu/include/imu/types/imu_event.hpp)), are
a `std::variant`: the start, the end of a step with the number of its step,
a data ready, and the calls of the step deadline, of the watchdog and of the
retry, each with the number of its start. The timers are `act::timer::Timer`
of the clocks the manager is given, each the one that
[the state machine](#the-state-machine) names.

The object holds `ImuManager::QUEUE_CAPACITY` events: two of each kind, the
call of a timer stopped since and the current one, while the handler keeps
up ([risks](#risks)). A `static_assert` checks
that it holds one of each kind, plus the one handled. A post refused is an
assertion, but for a data ready: it is a wake-up, and a flag keeps one at
most waiting. A data ready refused is counted by the object, and clears the
flag, so that the next one is posted; its time stays in a latch of its own,
which the handling of the data ready reads: the latest one wins.

On the flight controller board, the object is an
`act::ao::ActiveObject<ImuEvent, ImuManager::QUEUE_CAPACITY>`, with a stack
of 4 KB. Its priority is the highest below the thread of the timers, above
the one of the control loop
([ADR-0007](../../decisions/0007-the-control-loop-in-a-thread-of-its-own.md#decision)).

The data ready is `Pa15DataReady`
([pa15_data_ready.hpp](../../../cpp/lib/imu/include/imu/stm32f405/pa15_data_ready.hpp)):
INTA is wired to PA15, through the `sensor_board` connector
([wiring](../../hardware/hardware.md#wiring)). PA15 is JTDI at reset, free because the board is
debugged over SWD only. It is an input with a pull-down, so that an INTA
unplugged reads low and gives no storm of data readies; the line is the
EXTI line 15, on the rising edge.

The handler `EXTI15_10_IRQHandler` serves the lines 10 to 15 of EXTI. A later
user of a line from 10 to 14 must share it.

### The telemetry

`ImuManager` is given a node of [telemetry](telemetry.md#the-tree-and-its-paths),
under which it makes its own, `imu`. It publishes its measures in its thread,
just after the listener is told, with the time of the sample. An empty measure, a
failed read and a change of state publish nothing.

| Group       | Channels      | Unit    | Natural rate | Scale  | Offset |
| ----------- | ------------- | ------- | ------------ | ------ | ------ |
| `imu.gyro`  | `x`, `y`, `z` | `rad/s` | 1000 Hz      | 0.0011 | 0      |
| `imu.accel` | `x`, `y`, `z` | `m/s^2` | 1000 Hz      | 0.005  | 0      |
| `imu.mag`   | `x`, `y`, `z` | `uT`    | 71 Hz        | 0.01   | 0      |

Each scale holds the full range that `Gy86Backend` sets, with
[the correction](#the-correction).

### The logs

The reads and the compass are checked at the rate of the samples, and the
board logs at debug by default: a line per failure would flood the link of
the logs. A run of the same failure is not logged line by line
([CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected)):
a failure that repeats is logged at its first occurrence only, and its end
at info; the retries of a lost IMU are the exception, each one in debug. What
each case logs, as built, in
[imu_manager.cpp](../../../cpp/lib/imu/src/services/imu_manager.cpp):

| What                                | Logged                                                                                                           |
| ----------------------------------- | ---------------------------------------------------------------------------------------------------------------- |
| The IMU is lost                     | One warning, with why: the step that failed and how, the failed reads in a row, or no data ready.                |
| A retry fails                       | In debug, with the number of the retry. A configure that ends OK but gets no data ready is one.                  |
| `MEASURING` again after a loss      | One info, with the number of failed retries.                                                                     |
| A read fails without losing the IMU | A warning for the first one since `MEASURING` was told, nothing for the next ones.                               |
| The compass fails                   | A warning at the first failure, nothing while it lasts, an info at its return, with the reads it missed, if any. |

The failed reads that are not logged still reach the listener
([abs_imu_listener.hpp](../../../cpp/lib/imu/include/imu/services/abs_imu_listener.hpp)).
What failed is named by `imuStepName()` and `stepResultName()`, and the state
by `imuStateName()`.

A loose or unwired INTA shows as `LOST` with the warning "no data ready",
then debug lines of failed retries that say the same, and never `MEASURING`.
An IMU that does not answer shows a probe that failed with its reason. A
flapping IMU logs at each of its cycles ([risks](#risks)).

## Debt

- The system error of a lost IMU: raised where the IMU is lost, cleared where
  it is `MEASURING` again, each place marked by a `TBD` comment in
  `ImuManager`. TBD; blocked by the system errors of
  [diag](diag.md), which has none yet.
- The calibration is in the code: a new one needs a build and a flash. TBD: a
  calibration started from the ground, whose values the drone keeps, as
  [pre-flight](../../specs/scenarios/pre-flight.md#calibration) asks; blocked by
  `params`, which does not exist yet.
- The values of `DRONE_IMU_CONFIG` are provisional: found at the desk, whose metal
  turns the field by 3 to 6° from one record to the next. TBD: those of the drone,
  found outside; blocked by the GY-86 board, not fixed for good on the drone yet, and
  by the raw measures, which reach the laptop through the J-Link and its wires only.

## Rules not followed

- [CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected):
  the backend logs nothing: its steps end in interrupts, where nothing can
  be logged. It returns the failure of each step, and the manager, which
  detects it in the thread of its object, logs it.

## Risks

- The calibration belongs to one GY-86 board, where it is fixed: another one, or
  the same one moved, flies on wrong values until the calibration is done again.
  A board turned around the vertical shows in nothing but the heading, which is
  off by that angle: the level only sees a tilt.
- The offsets move with the temperature of the chips, which is not corrected.
- The offset of the compass holds the steady field of the drone, that of its
  motors and of its battery. The field of their currents, which changes with the
  throttle, is not corrected.
- A loose INTA wire looks like a lost IMU. The reason logged, no data ready
  rather than no answer, tells them apart ([the logs](#the-logs)).
- A flapping IMU, through an INTA wire that comes and goes or reads that
  fail after a good configure, cycles between `MEASURING` and `LOST` at the
  pace of `RETRY_DELAY`, and logs at least a warning and an info line at each
  cycle. The bench saw one bounce in nine unplugs: lost, back, lost again
  140 ms later, four log lines. Accepted by the owner: a flap needs a faulty
  wire, which these lines show. Keeping a run open across a short
  `MEASURING` is for when such a wire shows up.
- A read takes about 40 % of the bus at 1 kHz: the barometer fits, but its
  transfers, and the compass, may delay a read of the MPU-6050 by up to about
  0.2 ms ([i2c](i2c.md#the-shared-bus)), once in 20 samples, when INTA rises
  during a read of `baro`. No sample is lost: that read, 0.2 ms, then the one
  of the MPU-6050, 0.4 ms, and the compass, 0.2 ms, make 0.8 ms, less than the
  millisecond between two samples. The time of a sample does not change, as it
  is read at INTA. `baro-board-check` measures the delay.
- The queue of the object holds two events of each kind only while the
  handler keeps up within `STEP_DEADLINE`, the shortest delay of its timers
  ([the active object](#the-active-object)): a handler later than that may
  find more calls of one timer waiting than the queue holds, and the post
  refused fails its assertion.
- A field may be up to a period of the compass, about 13 ms, older than its
  time says: the compass measures on its own, and its data ready is not wired.
  At 200 °/s of yaw, that is about 3° of heading. Accepted by the owner until a
  flight mode uses the heading.
- The 75 Hz of the compass are a typical figure of its datasheet, with no
  tolerance: one slower than its turns gives a measure twice again.
- A read of the compass that never ends is aborted with its step by
  `STEP_DEADLINE`: the sample has no values, and that turn of the compass is not
  told.
- PA15 used as a data ready forbids JTAG, which the board does not use.
- The pitfalls of the I2C of the STM32F4, in the end of a read and after a
  glitch, are those of [i2c](i2c.md#risks).
