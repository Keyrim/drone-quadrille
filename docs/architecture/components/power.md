# power <!-- omit from toc -->

Read by: anyone who reads the voltage of the battery, or changes how it is
measured.
Changed: when the realisation of `power` changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
- [Variants](#variants)
- [Inside](#inside)
  - [The turns and the rounds](#the-turns-and-the-rounds)
  - [The state](#the-state)
  - [The active object](#the-active-object)
  - [The telemetry](#the-telemetry)
  - [The logs](#the-logs)
- [Debt](#debt)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)

## Code

[`cpp/lib/power`](../../../cpp/lib/power): the power of the drone, for now the
voltage of its battery, read from the [reports](esc.md#the-reports) of the ESC
and given to the ground. It measures and shows: it has no threshold.

Its manager, `PowerManager`
([power_manager.hpp](../../../cpp/lib/power/include/power/services/power_manager.hpp)),
gives nothing to another component: the voltage goes out by
[telemetry](#the-telemetry) and by [the logs](#the-logs). It is given the
`EscManager` of [esc](esc.md), whose `init()` has succeeded.

`PowerManager::init()` starts the reports of the ESC and posts the start to its
[active object](#the-active-object). It returns `false` when the reports do not
start, and `true` else, whether the ESC is powered or not.

## Variants

The code is the same on every node, and is tested on the laptop. It needs an
ESC with a telemetry line: only the flight controller board has one
([esc](esc.md#variants)). With the simulated ESC, `init()` returns `false`.

## Inside

### The turns and the rounds

`esc` has no thread: `power` makes the turns of its reports, one every
`TURN_PERIOD`, 25 ms, by a timer of the system clock, as the ESC answers in
real time. The first turn comes `BOOT_DELAY`, 5 s, after the start: the time
the ESC is left to boot.

A round is one turn per output of the ESC: four turns, 100 ms. At its last
turn, `power` reads the four reports, and the voltage of the battery is the
mean of their voltages (`batteryVoltageOf()`,
[battery_voltage.hpp](../../../cpp/lib/power/include/power/utilities/battery_voltage.hpp)).
An output with no report does not count, nor does a voltage of 0: an ESC that
answers is powered. A round where none counts has no voltage, rather than 0 V.

The mean is taken as it is, with no filter and no correction.

### The state

| State       | Lasts                                                                                                         |
| ----------- | ------------------------------------------------------------------------------------------------------------- |
| `STARTING`  | From the start until the first round with a voltage.                                                          |
| `MEASURING` | From a round with a voltage, until the voltage is lost.                                                       |
| `LOST`      | From `ROUNDS_BEFORE_LOSS` rounds in a row with no voltage, 1 s, in `MEASURING`, until a round with a voltage. |

The turns go on in every state: a battery plugged in long after the start, the
board fed by USB until then, is measured with nothing to do. The values are in
[power_timings.hpp](../../../cpp/lib/power/include/power/constants/power_timings.hpp).

### The active object

`power` runs in the thread of an active object of `act_ao`, which the program
owns, and starts once `init()` succeeded: the manager is given it as an
`act::ao::AbsActiveObject<PowerEvent>`, of which it is the handler, as
[baro](baro.md#the-active-object). The events, `PowerEvent`
([power_event.hpp](../../../cpp/lib/power/include/power/types/power_event.hpp)),
are a `std::variant`: the start, and the turn due, with the number of the start
of its timer.

The timer is an `act::timer::Timer` of the system clock the manager is given,
started once for `BOOT_DELAY`, then periodic from the first turn. The turn due
is a wake-up: a flag keeps one at most waiting, so that a handler late by many
periods makes one turn, not all those it missed. The object holds
`PowerManager::QUEUE_CAPACITY` events.

### The telemetry

`PowerManager` is given a node of [telemetry](telemetry.md#the-tree-and-its-paths),
under which it makes its own, `power`.

| Group           | Channels  | Unit | Natural rate | Scale | Offset |
| --------------- | --------- | ---- | ------------ | ----- | ------ |
| `power.battery` | `voltage` | `V`  | 10 Hz        | 0.01  | 0      |

A sample is published at the end of each round that has a voltage, at the
logical time taken then. A round with none publishes nothing.

### The logs

As built, in
[power_manager.cpp](../../../cpp/lib/power/src/services/power_manager.cpp):

| What                                        | Logged                                                                                                              |
| ------------------------------------------- | ------------------------------------------------------------------------------------------------------------------- |
| `MEASURING` is entered                      | One info, with the voltage.                                                                                         |
| No voltage yet after 50 rounds, 5 s         | One info, once: the ESC does not answer, is it powered? Then the answers dropped since the start by reason.         |
| `LOST` is entered                           | One warning, with the last voltage, and the answers dropped since the last round with a voltage by reason.          |
| An answer is dropped while `MEASURING`      | A warning for the first one since the state was entered, with its reason and its output, nothing for the next ones. |
| An answer is dropped in another state       | Nothing.                                                                                                            |
| The reports of the ESC do not start at init | Nothing: [esc](esc.md#the-logs) logs why.                                                                           |

## Debt

- No voltage was ever read: [the ESC does not answer](esc.md#debt). Until it does, `power`
  stays in `STARTING`, its group is empty, and the log tells it once. TBD; blocked by the
  first answer of the ESC.
- No warning and no critical threshold on the voltage, as the
  [specs](../../specs/scenarios/failsafe.md) ask. TBD; blocked by the first
  readings of the voltage.
- No voltage in simulation: the simulated drone has none. TBD; blocked by the
  condition of the [arming](../../specs/scenarios/arming.md#what-the-drone-does)
  on the battery.

## Rules not followed

None.

## Risks

- Each ESC measures with its own error: when one does not answer, the mean
  moves a little.
- The voltage may be off from that of the battery. TBD: by how much; blocked
  by the first [reading](#debt).
