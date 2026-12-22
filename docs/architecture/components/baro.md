# baro <!-- omit from toc -->

Read by: anyone who uses the pressure of the barometer, who writes the
backend of another barometer, or who ports `baro` to a node.
Changed: when the realisation of `baro` changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
- [Variants](#variants)
- [Inside](#inside)
  - [The beat](#the-beat)
  - [The state machine](#the-state-machine)
  - [The public state](#the-public-state)
  - [The backend](#the-backend)
  - [The active object](#the-active-object)
  - [The telemetry](#the-telemetry)
  - [The logs](#the-logs)
- [Debt](#debt)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)

## Code

[`cpp/lib/baro`](../../../cpp/lib/baro): the pressure and the temperature of
the barometer. It is laid out as [imu](imu.md), which it copies. A component
uses it through `BaroManager`
([baro_manager.hpp](../../../cpp/lib/baro/include/baro/services/baro_manager.hpp)):
it is given a listener, `AbsBaroListener`
([abs_baro_listener.hpp](../../../cpp/lib/baro/include/baro/services/abs_baro_listener.hpp)),
which receives one model, `BaroData`
([baro_data.hpp](../../../cpp/lib/baro/include/baro/models/baro_data.hpp)):

- the [public state](#the-public-state);
- the logical time of the sample: the one when the thread of `baro` takes the
  read due, after the [beat](#the-beat) asked it;
- the pressure in Pa and the temperature in °C, each a `float` in a
  `std::optional`, empty when it was not measured: the barometer is not
  `MEASURING`, or its read failed.

The altitude is not given: it is computed from the pressure by
[attitude](attitude.md).

When the listener is called, and why a call is short, is the contract of
`AbsBaroListener`, in
[abs_baro_listener.hpp](../../../cpp/lib/baro/include/baro/services/abs_baro_listener.hpp).

`BaroManager::init()` posts the start to its
[active object](#the-active-object), then starts the backend, and returns
`true`, whatever the chip answers. A barometer missing at power-up is `LOST`,
then tried again until it answers. Nothing that a retry cannot mend can fail
in it, so it always returns `true`.

## Variants

`baro` is made of the two layers of [imu](imu.md#variants), so that the
barometer can change with nothing above it changing:

- `BaroManager` and `BaroStateMachine`, generic, built on every node: they
  know no barometer, no register and no bus.
- A backend, behind `AbsBaroBackend`
  ([abs_baro_backend.hpp](../../../cpp/lib/baro/include/baro/services/abs_baro_backend.hpp)):
  the chip of one barometer.

What differs between the nodes is given by the program: the thread of
`baro`, an [active object](#the-active-object), and the timer managers of its
two clocks, `time::Clocks` ([time](time.md)).

| Backend          | What it is                                                                                  |
| ---------------- | ------------------------------------------------------------------------------------------- |
| `Bmp581Backend`  | The [BMP581](../../hardware/hardware.md#barometer) over [i2c](i2c.md). Portable code.       |
| `SimBaroBackend` | The barometer of a simulated drone, in [sim](sim.md#the-simulated-sensors). It never fails. |

On the flight controller board, the program `flight-controller` gives
`Bmp581Backend` a port of the shared bus, `I2cBusPort`, and the manager an
`act::ao::ActiveObject` and the timer manager of the board, for both clocks.
The port of [imu](imu.md) is made first, so that it goes first when both wait
([i2c](i2c.md#the-shared-bus)). `baro` holds no code of the board: it builds
on every node and is tested on the laptop. The program makes the shared bus
and its ports before `baro`, and starts no sensor without them. In simulation,
it gives the manager a queue of [the step](sim.md#the-step).

In both, the listener is a `NullBaroListener`: the pressure is only published.
TBD: what takes it; blocked by the altitude of `attitude`.

The test programs of `baro` are `baro-board-check` on the board, together with
`imu`, and `attitude-sim-check` in simulation, both described in
[tests](../../process/tests.md#manual-tests).

## Inside

### The beat

No INT pin of the BMP581 is wired: `baro` reads on a timer. The manager has
an `act::timer::Timer` of the logical clock, started periodic, every
`READ_PERIOD`, when the machine starts, so that a paused or accelerated
simulation paces the reads as it paces the flight.

1. The call of the timer posts that a read is due to the active object of
   `baro`. Its thread takes the logical time then: it is the time of the
   sample.
2. If the machine is measuring, the thread asks the backend to read. The read
   runs on the bus and ends in an interrupt, which posts the end of the step.
3. In the thread, the state machine takes the result, and the manager calls
   the listener with the data.

As for `imu`, the interrupt of the backend, the calls of the timers and
`init()` only post their event; the thread of the object feeds the events to
the state machine, in the order they came, and applies the actions it
answers.

A call that comes while a read still runs makes no second read: the sample is
counted as missed (`missedSamples()` of the manager).

### The state machine

`BaroStateMachine`
([baro_state_machine.hpp](../../../cpp/lib/baro/include/baro/services/baro_state_machine.hpp))
is the one of [imu](imu.md#the-state-machine), pure, copied: two machines
nearly alike, until they are made one ([debt](#debt)). It holds the
deadlines, the retries and the recovery; the manager applies its actions.

```text
PROBING ──OK──> CONFIGURING ──OK──> MEASURING
   ^  │failed         │failed           │ READ_FAILURES reads
   │  └─────> LOST <──┴─────────────────┘ failed in a row
   └── after RETRY_DELAY ──┘
```

Its differences from `imu`:

- **No watchdog**: the timer is the beat, so a barometer that stops answering
  shows as failed reads, and `READ_FAILURES` of them in a row lose it.
- **`MEASURING` is told at the first read that ends OK** after a configure,
  the evidence that the chip measures, as the first data ready is for `imu`
  ([the public state](#the-public-state)).
- **The compass** does not exist: a read is one transfer.

Each step has a deadline, `STEP_DEADLINE`, and a lost barometer is probed
again after `RETRY_DELAY`, as `imu`. The values are in
[baro_timings.hpp](../../../cpp/lib/baro/include/baro/constants/baro_timings.hpp).
`READ_PERIOD` is on the logical clock; `STEP_DEADLINE` and `RETRY_DELAY`,
which time the bus, are on the system clock
([time](time.md), [concepts](../concepts.md#time)). A step that was aborted
and whose end comes late is dropped, as for `imu`: the end carries the number
of its step, which moves on at each step and at each abort, and a call of a
timer stopped or started again since is dropped too, as it carries the number
of its start, which is no longer current
([imu](imu.md#the-state-machine)).

### The public state

The state told to the outside is coarse, as for `imu`.

| Public state | Lasts                                                                                                                              |
| ------------ | ---------------------------------------------------------------------------------------------------------------------------------- |
| `STARTING`   | From the start until the first read that ends OK: probing, configuring, then reading.                                              |
| `MEASURING`  | From a read that ends OK after a good configure: samples are coming.                                                               |
| `LOST`       | From the loss until the first read that ends OK after a retry. The retries do not show: the barometer stays `LOST` to the outside. |

A good configure enters the internal `MEASURING`, but `MEASURING` is told only
at the first read that ends OK: the change is told to the listener first, then
the sample. Until then the failed reads are not told, and they count towards
`READ_FAILURES`: a retry whose reads all fail is a failed retry of the run, and
the barometer stays `LOST` ([risks](#risks)). The read that loses the
barometer gives no sample.

Why the barometer was lost is in the logs, not in the data.

### The backend

`AbsBaroBackend` offers three asynchronous steps, probe, configure and read,
each answering once with a `StepResult`
([step_result.hpp](../../../cpp/lib/baro/include/baro/types/step_result.hpp)),
as the backend of [imu](imu.md#the-backend); it has no data ready. Two
results are proper to `baro`: `NOT_READY`, the chip answers but its NVM is not
ready, and `NO_DATA`, the chip holds no measurement.

For `Bmp581Backend`
([bmp581_backend.hpp](../../../cpp/lib/baro/include/baro/services/bmp581_backend.hpp)):

- probe recovers the bus if it needs to, reads `CHIP_ID` at `0x47`, the
  address of the breakout as delivered, then at `0x46`, its address with the
  jumper closed, when `0x47` does not answer. `0x50` or `0x51` is the chip,
  another value is a wrong device. Then it reads `STATUS`: the NVM must be
  ready and without error. When it is not, the probe writes a soft reset to
  the chip and ends `NOT_READY`: the chip of the bench, just powered, reads
  `STATUS` `0x01`, its NVM not ready, until a reset, and the next probe,
  `RETRY_DELAY` later, finds it ready. The address that answered is kept for
  the steps that follow, and `address()` gives it, so that the program can
  log it;
- configure writes every register, whatever the chip holds, as
  [imu](imu.md#the-backend) does for the GY-86: one transfer per register,
  with no wait between the standby and the normal mode. The registers and
  their values are in
  [bmp581_backend.cpp](../../../cpp/lib/baro/src/services/bmp581_backend.cpp),
  with their meaning: the standby, the IIR filter off (filtering is the job
  of `attitude`), the oversampling, then the normal mode at 50 Hz;
- read gets 6 bytes, the temperature then the pressure. The raw bytes are kept
  by the interrupt of the end of the transfer; `measures()` converts them in
  the thread of `baro`. A temperature or a pressure of three bytes `0x7F` is a chip that
  was reset, or has not measured yet: the read fails with `NO_DATA`. That
  shows for the first reads after a configure, or after a reset quicker than
  `READ_FAILURES` reads.

The step of the backend is set before its transfer starts, as the contract of
the bus asks
([abs_i2c_bus.hpp](../../../cpp/lib/i2c/include/i2c/services/abs_i2c_bus.hpp)).
The bus is a port of the [shared bus](i2c.md#the-shared-bus): a transfer that
finds the bus taken waits for its turn, and `BUSY` does not come from the other
user.

The oversampling and the rate are those of ArduPilot, constants for now until
`params` exists. A read every 20 ms of a chip that measures every 20 ms, with
no data ready, gets a sample sometimes twice, or skips one ([risks](#risks)).

### The active object

`baro` runs in the thread of an active object of `act_ao`, which the program
owns, and starts once `init()` succeeded: the manager is given it as an
`act::ao::AbsActiveObject<BaroEvent>`, of which it is the handler, as
[imu](imu.md#the-active-object). The events, `BaroEvent`
([baro_event.hpp](../../../cpp/lib/baro/include/baro/types/baro_event.hpp)), are
a `std::variant`: the start, the end of a step with the number of its step,
and the calls of the read timer, of the step deadline and of the retry, each
with the number of its start. The timers are `act::timer::Timer` of the clocks
the manager is given, each the one that [the state machine](#the-state-machine)
names.

The object holds `BaroManager::QUEUE_CAPACITY` events: two of each kind, the
call of a timer stopped since and the current one, while the handler keeps
up ([risks](#risks)). A `static_assert` checks
that it holds one of each kind, plus the one handled. A post refused is an
assertion, but for the read due: it is a wake-up, and a flag keeps one at
most waiting, so that a handler late by many periods does not fill the queue.
A read due refused is counted by the object, and clears the flag, so that the
next one is posted; the handling of the read due clears the flag, then takes
the logical time of the moment.

On the flight controller board, the object is an
`act::ao::ActiveObject<BaroEvent, BaroManager::QUEUE_CAPACITY>`, with a stack
of 4 KB. Its priority is in
[ADR-0007](../../decisions/0007-the-control-loop-in-a-thread-of-its-own.md#decision).
`baro-board-check`, which runs without `attitude`, sets it just below the one of
`imu`.

### The telemetry

`BaroManager` is given a node of [telemetry](telemetry.md#the-tree-and-its-paths),
under which it makes its own, `baro`. It publishes its measures as
[imu](imu.md#the-telemetry) does, after the listener is told.

| Group              | Channels | Unit   | Natural rate | Scale | Offset  |
| ------------------ | -------- | ------ | ------------ | ----- | ------- |
| `baro.pressure`    | `p`      | `Pa`   | 50 Hz        | 0.5   | 101 325 |
| `baro.temperature` | `t`      | `degC` | 50 Hz        | 0.01  | 0       |

The offset is the pressure at sea level. A pressure out of 84 941 to
117 708 Pa is published saturated; the listener is told the measure itself.

### The logs

The logs are those of [imu](imu.md#the-logs), without the compass, and with
the same rule for a run of the same failure
([CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected)).
As built, in
[baro_manager.cpp](../../../cpp/lib/baro/src/services/baro_manager.cpp):

| What                                      | Logged                                                                             |
| ----------------------------------------- | ---------------------------------------------------------------------------------- |
| The barometer is lost                     | One warning, with why: the step that failed and how, or the failed reads in a row. |
| A retry fails                             | In debug, with the number of the retry.                                            |
| `MEASURING` again after a loss            | One info, with the number of failed retries.                                       |
| A read fails without losing the barometer | A warning for the first one since `MEASURING` was told, nothing for the next ones. |

The failed reads that are not logged still reach the listener. What failed is
named by `baroStepName()` and `stepResultName()`, and the state by
`baroStateName()`.

At each start of the board, `baro` is lost once, its probe failed with
`not ready`, then `MEASURING` at the first retry: the reset of the probe above.
A barometer that does not answer shows as a probe that failed with its reason;
one that is unplugged shows as reads that end `no answer` (or `bus error`),
and is lost within `READ_FAILURES` reads. Once it is plugged back, a retry's
probe finds it and configures it. `no data` shows only for the first reads
after a configure, or after a reset quicker than `READ_FAILURES` reads.

## Debt

- The system error of a lost barometer: raised where it is lost, cleared where
  it is `MEASURING` again, each place marked by a `TBD` comment in
  `BaroManager`. TBD; blocked by the system errors of [diag](diag.md), which
  has none yet.
- One state machine for `imu` and `baro`: the machine of `baro` is a copy of
  the one of `imu`, which did not change while its fixes landed on its own
  branch. They become one once those fixes are merged, which is the owner's
  choice.
- The guard that keeps a read of `baro` from the moment just before a read of
  the MPU-6050 (`baro` would read only just after a read of the IMU, and
  alone when the IMU is lost). TBD; blocked by the measure of the delay that
  the sharing costs `imu` ([imu](imu.md#risks)), which `baro-board-check` gives
  on the bench.

## Rules not followed

- [CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected):
  the backend logs nothing: its steps end in interrupts, where nothing can be
  logged. It returns the failure of each step, and the manager, which detects
  it in the thread of its object, logs it.

## Risks

- The settings of the BMP581 come from ArduPilot, Zephyr and the Bosch API,
  not from its datasheet, which could not be read: the oversampling at 50 Hz,
  the absence of a wait after the standby, the values of `CHIP_ID`, the soft
  reset of a chip not ready. The bench confirms them for the chip it has.
- A read every `READ_PERIOD` of a chip that measures at the same rate, with no
  data ready: a sample is sometimes read twice, or skipped.
- The first sample after a configure may take up to a period: that is why
  `READ_FAILURES` is 5 rather than 3.
- A flapping barometer cycles between `MEASURING` and `LOST` at the pace of
  `RETRY_DELAY`, and logs at least a warning and an info line at each cycle,
  as [imu](imu.md#risks).
- A device that holds the bus fails both sensors, `imu` and `baro`
  ([i2c](i2c.md#risks)).
- A read of `baro` delays a read of the MPU-6050: the cost is in the risks of
  [imu](imu.md#risks).
- The queue of the object holds two events of each kind only while the
  handler keeps up within `STEP_DEADLINE`, the shortest delay of its timers
  ([the active object](#the-active-object)): a handler later than that may
  find more calls of one timer waiting than the queue holds, and the post
  refused fails its assertion.
- The object of `baro` adds its stack to the RAM of the board.
- Above about 1 500 m, under 84 941 Pa, the pressure published is saturated
  ([the telemetry](#the-telemetry)): the ground no longer sees it change.
