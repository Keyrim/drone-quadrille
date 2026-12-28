# motor <!-- omit from toc -->

Read by: anyone who asks a thrust of the motors, who cuts them or ends a cut, who
changes which motor is where or the thrust curve, or who ports `motor` to a node.
Changed: when the realisation of `motor` changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
  - [What goes in, what goes out](#what-goes-in-what-goes-out)
- [Variants](#variants)
- [Inside](#inside)
  - [The thrust curve](#the-thrust-curve)
  - [The place of each motor](#the-place-of-each-motor)
  - [The motor cut](#the-motor-cut)
  - [The logs](#the-logs)
- [Debt](#debt)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)

## Code

[`cpp/lib/motor`](../../../cpp/lib/motor): the thrusts wanted of the four motors, each by
its place on the drone, turned into the commands of [esc](esc.md), and the
[motor cut](#the-motor-cut). A component uses it through `MotorManager`
([motor_manager.hpp](../../../cpp/lib/motor/include/motor/services/motor_manager.hpp)).

### What goes in, what goes out

`apply()` takes `MotorThrusts`
([motor_thrusts.hpp](../../../cpp/lib/motor/include/motor/models/motor_thrusts.hpp)), one
thrust for each place: front right, rear left, front left, rear right. A thrust is a share
of the most that a motor gives:

| Thrust                                    | The motor of that place                                          |
| ----------------------------------------- | ---------------------------------------------------------------- |
| 0, or under                               | Is stopped.                                                      |
| Above 0, however small, up to 1           | Is told to turn, and gives its most at 1. Above 1 is taken as 1. |
| One of the four not a number, or infinite | The four are stopped.                                            |

Each call sends four commands to `esc`, and returns what `esc` answers. It never waits:
`motor` has no thread, and `esc` keeps the commands going until the next call, for
[a time](esc.md#the-hold) at most. While the motors are cut, the four commands are stops,
and the thrusts are not looked at.

Three things are not here, but in [attitude](attitude.md), which makes the thrusts:

- **The idle**: here, a thrust of 0 stops a motor, whether the drone is armed or not. The
  [mix](attitude.md#the-mix) never goes under its idle in flight ([debt](#debt)).
- **The motor cap**: here, a thrust goes up to 1. The mix holds the cap, 1 today, so no limit.
  It is a cap of the thrust, where the [glossary](../../specs/glossary.md#domain-terms) says
  of the command: the same at 1, but not under, on the [curve](#the-thrust-curve) of the drone.
- **The telemetry**: `motor` publishes nothing. The thrusts it is given are in the group
  [`attitude.thrusts`](attitude.md#the-telemetry).

`init()` cuts the motors, then checks the [settings](#variants): it returns `false` when
[they are wrong](#the-place-of-each-motor). Until it succeeds, `apply()` sends stops, even
after a release.

## Variants

None: the same code runs on every node, and is tested on the laptop. It knows neither the
ESC nor whether the drone is simulated: that is the [backend](esc.md#variants) of `esc`.
What changes with the drone is its settings, which the program gives, `MotorConfig`
([motor_config.hpp](../../../cpp/lib/motor/include/motor/models/motor_config.hpp)): the
place of each motor, the way that they turn, and the thrust curve.

| Drone                                                 | Settings                                                                                                               | The front right motor turns                 | The places                                                          | The curve                                                  |
| ----------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------- | ------------------------------------------- | ------------------------------------------------------------------- | ---------------------------------------------------------- |
| The drone                                             | `DRONE_MOTOR_CONFIG` ([drone_motor_config.hpp](../../../cpp/lib/motor/include/motor/stm32f405/drone_motor_config.hpp)) | [Clockwise](../../hardware/hardware.md#esc) | Those of the [outputs](../../hardware/hardware.md#esc) of the drone | 0.55, [not measured](#debt)                                |
| The drone of [Gazebo](sim.md#the-drone-and-the-world) | `MotorConfig{}`, the values by default                                                                                 | Counterclockwise, as its rotor              | In the order of the outputs, as its rotors are                      | 1, exact: a command is [a speed](sim.md#the-simulated-esc) |

The program `flight-controller` starts `esc`, then `motor`, before `attitude` and the
sensors, on the board and in simulation. [The loop](attitude.md#the-loop) of `attitude` gives
the thrusts: it calls `apply()` at each of its turns, 1000 times a second.

In simulation, [flight](flight.md) releases the motors, when the pilot
[arms](flight.md#the-arming), and [cuts](flight.md#the-cuts) them: with no radio, nothing arms,
and Gazebo gets stops only. On the board, `flight-controller` runs without `flight`, and never
calls `release()`: the ESC gets stops only, and no motor turns. TBD: what else cuts them; blocked
by `estop`.

The test programs of `motor` are `motor-board-check` on the board, which turns the
[motors on the bench](../../process/tests.md#motors-on-the-bench), and `motor-sim-check` in
simulation, both described in [tests](../../process/tests.md#manual-tests).

## Inside

### The thrust curve

The thrust of a propeller goes as the square of its speed. In Gazebo, a command is a speed:
it is the square root of the thrust. A real ESC takes something closer to a voltage: its
command is between that root and a straight line. One setting, the curve `e`, from 0 to 1,
says where, as in ArduPilot:

```text
thrust  = (1 - e) * command + e * command^2
command = 2 * thrust / ((1 - e) + sqrt((1 - e)^2 + 4 * e * thrust))
```

`commandFor()`
([thrust_curve.hpp](../../../cpp/lib/motor/include/motor/utilities/thrust_curve.hpp))
calculates the second line, which is the first one solved.

| `e`             | The command                        | For a thrust of 0.04 | For a thrust of 0.25 |
| --------------- | ---------------------------------- | -------------------- | -------------------- |
| 0               | The thrust itself, a straight line | 0.04                 | 0.25                 |
| 0.55, the drone | Between the two                    | 0.081                | 0.380                |
| 1, Gazebo       | The square root of the thrust      | 0.2                  | 0.5                  |

On every curve, a thrust of 0 gives a command of 0 and a thrust of 1 a command of 1,
exactly, and a thrust above 0 gives a command above 0.

The curve is here, and not above nor below, for two reasons. Thrusts add up, and commands
do not: what mixes thrusts knows nothing of the propellers. And the same code runs on the
board and in simulation, where a curve in the backend of `esc` would be written twice.

### The place of each motor

`MotorOrder` says which output of the ESC each place is on. It counts the outputs from 0:
the output 1 of [hardware](../../hardware/hardware.md#esc) is 0 in it.

`isValid()` refuses an output that does not exist, one used twice, and a curve that is not
from 0 to 1. It is asked twice:

- when the program is compiled: a `static_assert` follows `DRONE_MOTOR_CONFIG`, so that
  wrong settings of the drone do not build;
- by `init()`, for any settings: it returns `false`, and the motors stay stopped.

Neither sees two motors swapped: each output is still used once. Only
[the bench](../../process/tests.md#manual-tests) tells whether the motor that turns is at the
place named.

The way that each motor turns, seen from above, for the two values of `MotorSpin`
([motor_spin.hpp](../../../cpp/lib/motor/include/motor/models/motor_spin.hpp)):

| Place       | `FRONT_RIGHT_COUNTERCLOCKWISE` | `FRONT_RIGHT_CLOCKWISE` |
| ----------- | ------------------------------ | ----------------------- |
| Front right | Counterclockwise               | Clockwise               |
| Rear left   | Counterclockwise               | Clockwise               |
| Front left  | Clockwise                      | Counterclockwise        |
| Rear right  | Clockwise                      | Counterclockwise        |

The two motors of a diagonal turn the same way, the other two the other way, so that their
torques cancel out. `motor` turns none by this setting: it gives it to
[the mix](attitude.md#the-mix), by `spin()`. Nothing checks it: with the wrong one, the drone
spins faster and faster. Only the bench tells the way that a motor turns.

### The motor cut

`motor` holds the [motor cut](../../specs/scenarios/failsafe.md#motor-cut). What it
guarantees:

- **The motors are cut from the start.** `init()` cuts them too, whether it succeeds or not:
  a release made before it is dropped.
- **Only `release()` ends a cut.** Neither a thrust nor time does.
- **Any thread** may call `cut()`, `release()` and `isCut()`, which never wait. Between a
  `cut()` and a `release()`, the last one wins. `apply()` is called from one thread.
- **A cut acts at the next `apply()`**: `cut()` sends nothing by itself. Each `apply()` that
  starts once `cut()` has returned sends four stops, until a release. One that runs at the
  same time as `cut()` may still send its thrusts.
- **When `apply()` is not called any more**, a cut sends nothing:
  [the hold](esc.md#the-hold) of `esc` stops the motors, cut or not. The hold is no cut
  ([risks](#risks)).

### The logs

As built, in
[motor_manager.cpp](../../../cpp/lib/motor/src/services/motor_manager.cpp):

| What                                                 | Logged                                                                                                                            |
| ---------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------- |
| `init()` refuses the settings                        | One error: `not started`, and what the settings need.                                                                             |
| `apply()` sees that the cut has changed              | One info: `released`, or `cut: the motors are stopped`. It comes once the commands are sent, so that it does not delay the stops. |
| A thrust is not finite, or the commands are not sent | Nothing here: `esc` [logs it](esc.md#the-logs).                                                                                   |

The cut of the start is no change: it is not logged.

## Debt

- The curve of the drone is not measured: 0.55 is the one that ArduPilot gives to propellers
  of 5 inches, for want of a measurement. TBD: its value; blocked by a measurement of the
  thrust, on a stand or in the first flights. It is lower if the ESC already straightens its
  curve, as some do. With a wrong one the drone still flies, but the control reacts more at
  one end of the throttle than at the other.
- The idle of an [armed](../../specs/scenarios/arming.md#what-the-pilot-sees) drone, in
  [attitude](attitude.md#the-mix), is not measured: a thrust of 0.01, which the curve of the
  drone makes a command of 0.022. On a 4S battery, with no propeller, each motor starts at it,
  with little to spare. TBD: the same on the 6S battery of the drone; blocked by the lowest
  command at which each one starts on it ([hardware](../../hardware/hardware.md#esc)).

## Rules not followed

None.

## Risks

- **A cut, then a release, between two calls of `apply()`**, is neither applied nor logged.
  In a program that flies, [flight](flight.md#the-cuts) alone releases, never in the call that
  cut, and from the thread it cuts from. But a release could hide the cut of another thread.
  TBD: how a cut is never lost; blocked by `estop`, before the first arming of the drone.
- **A silence of the thrusts does not cut the motors.** With no `apply()` for longer than
  [the hold](esc.md#the-hold), `esc` stops them; the next `apply()` turns them again, with no
  `release()`, and answers `OK`: only [a log of `esc`](esc.md#the-logs) tells it.
  [Failsafe](../../specs/scenarios/failsafe.md#motor-cut) says that after a motor cut, nothing
  restarts the motors but a new arming. TBD: whether such a silence is to cut for good; blocked
  by the owner's choice, before the first arming of the drone.
- **Two motors swapped** in the order are not refused
  ([the place of each motor](#the-place-of-each-motor)), and a control that turns the wrong
  motors flips the drone. So the bench is done again when the order or the wires change.
