# attitude <!-- omit from toc -->

Read by: anyone who uses the attitude of the drone, who asks it to turn, or who
changes how the attitude is calculated or how the drone is controlled.
Changed: when the realisation of `attitude` changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
- [Variants](#variants)
- [Inside](#inside)
  - [The loop](#the-loop)
  - [The setpoint and the last attitude](#the-setpoint-and-the-last-attitude)
  - [The active object](#the-active-object)
  - [The filter](#the-filter)
  - [The Kalman filter](#the-kalman-filter)
  - [The angle loop](#the-angle-loop)
  - [The control](#the-control)
  - [The mix](#the-mix)
  - [The state](#the-state)
  - [The state of the heading](#the-state-of-the-heading)
  - [The telemetry](#the-telemetry)
  - [The logs](#the-logs)
- [Debt](#debt)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)

## Code

[`cpp/lib/attitude`](../../../cpp/lib/attitude): the orientation of the drone and
its angular rates, from the measures of [imu](imu.md), and the control loop, which
goes from those measures to the thrust wanted of each motor. A component uses it
through `AttitudeManager`
([attitude_manager.hpp](../../../cpp/lib/attitude/include/attitude/services/attitude_manager.hpp)):
it is the listener that the program gives to `imu`, runs [the loop](#the-loop), and
is itself given a listener, `AbsAttitudeListener`
([abs_attitude_listener.hpp](../../../cpp/lib/attitude/include/attitude/services/abs_attitude_listener.hpp)),
which receives one model, `AttitudeData`
([attitude_data.hpp](../../../cpp/lib/attitude/include/attitude/models/attitude_data.hpp)):

- the [state](#the-state);
- the logical time of the sample of `imu`, or of the change of state;
- the [orientation](imu.md#the-axes), a quaternion;
- the angular rate in rad/s, in the axes of the drone, less the offset
  [the filter](#the-filter) learnt;
- the [state of the heading](#the-state-of-the-heading).

The orientation and the rate are in a `std::optional`, empty unless the state
is `READY`. When the listener is called, and why a call is short, is the
contract of `AbsAttitudeListener`.

A calculation uses the quaternion, right at any angle. `anglesOf()`
([angles_of.hpp](../../../cpp/lib/attitude/include/attitude/utilities/angles_of.hpp))
turns it into the [angles](../concepts.md#axes) that a person reads, for the
logs and the ground. `tiltOf()`, beside it, gives how far the drone leans, in
degrees, whatever its heading.

A component asks the drone to turn by `setSetpoint()`, which takes one of two models, each
with the throttle, from 0 to 1:

- `RateSetpoint`
  ([rate_setpoint.hpp](../../../cpp/lib/attitude/include/attitude/models/rate_setpoint.hpp)):
  the three angular rates wanted, in rad/s in the axes of the drone;
- `AngleSetpoint`
  ([angle_setpoint.hpp](../../../cpp/lib/attitude/include/attitude/models/angle_setpoint.hpp)):
  the angles wanted around X and around Y, in rad, of the signs of
  [the axes](imu.md#the-axes), and the yaw rate wanted around the vertical, in rad/s.

It reads the last attitude by `lastAttitude()`. Both are called
[from any thread](#the-setpoint-and-the-last-attitude).

The thrusts go to [motor](motor.md), which the program gives to the manager.

The manager owns the services that the loop calls:

- `AttitudeEstimator`
  ([attitude_estimator.hpp](../../../cpp/lib/attitude/include/attitude/services/attitude_estimator.hpp))
  makes the attitude from the measures;
- `RateController`
  ([rate_controller.hpp](../../../cpp/lib/attitude/include/attitude/services/rate_controller.hpp))
  makes the thrust wanted of each motor, from the rates asked and the angular rate of
  that attitude: [the control](#the-control), then [the mix](#the-mix). Asked for angles, it is
  given the rates of [the angle loop](#the-angle-loop).

`AttitudeManager::init()` returns `true`: nothing in it can fail. The program calls
it before it starts the object of `attitude` and that of `imu`. When it stops, it
stops the timers before the object of `attitude`: a [backup](#the-loop) that fires
once the object is stopped is refused, which is an assertion, as in `imu`.

## Variants

None: the same code runs on every node, and is tested on the laptop. It knows
neither the IMU nor the board: `imu` gives its measures calibrated, in the axes
of the drone. The program gives it its thread, an
[active object](#the-active-object), the timer managers of its clocks,
`time::Clocks` ([time](time.md)), and [the filter](#the-filter), which it picks and owns.

On the board, the filter is the simple one, and none is observed. The simulated drone has the
two: the simple one flies by default and the Kalman filter is observed, or the other way with
`--filter kalman` ([sequences](../../process/sequences.md#play)). The checks in simulation have
the simple one alone.

The program `flight-controller` runs `attitude` over `motor`, on the board and in
simulation, and gives it the listener of [flight](flight.md#the-events), which wakes it when
the attitude asks for something. `flight` gives the setpoint, reads the last attitude, and
[releases](motor.md#variants) the motors when the pilot arms.

The test programs of `attitude` are `attitude-board-check` on the board and
`attitude-sim-check` in simulation, against the exact attitude, described in
[tests](../../process/tests.md#manual-tests). Both keep the motors cut, and that of the
board sends the ESC nothing, not even stops.

## Inside

### The loop

The control loop makes a turn at each sample of the IMU, in a thread of its own
([ADR-0007](../../decisions/0007-the-control-loop-in-a-thread-of-its-own.md)):

1. `imu` calls the manager, in the thread of `imu`. The manager keeps the data, the
   **deposit**, and posts a wake-up to its [active object](#the-active-object).
   Nothing is calculated in that call.
2. In the thread of `attitude`, the turn takes the deposits that are new. It gives
   the estimator the sample, or the change of state, with the thrusts of the turn before,
   which the motors followed until then; then the field of the compass, read in the step
   of that sample or before.
3. The manager takes the setpoint, makes rates of it when it is one of angles
   ([the angle loop](#the-angle-loop)), and gives `motor` the four thrusts of the turn, by one
   call of `apply()`.
4. At the end of the turn, the manager tells its listener the attitude that the
   estimator made, if any, then [publishes](#the-telemetry) it with the setpoint and
   the thrusts.

The thrusts of a turn:

| The turn                                              | The thrusts                                                                                              |
| ----------------------------------------------------- | -------------------------------------------------------------------------------------------------------- |
| `READY`, with a sample that has values                | Those of [the control](#the-control).                                                                    |
| `READY`, with none: the backup, or a read that failed | Those of the turn before: [the hold](esc.md#the-hold) of `esc` goes on until `imu` says that it is lost. |
| Any other [state](#the-state)                         | Four 0, which stop the motors. The control is held at its start.                                         |
| The motors [cut](motor.md#the-motor-cut)              | The same, whatever the state: the first thrusts after a release owe nothing to the flight before.        |

There is one place per kind of data, the IMU and the compass: the last deposit wins,
and is given to the estimator once. The places are written and taken under one
`act::os::CriticalSection`, held for a copy only, so that `imu` never waits for a
turn. A sample with values written over before a turn took it is counted,
`overwrittenSamples()`: one lost costs little, as the next one turns the drone over
the whole span. The deposit of the compass posts no wake-up: it comes just after a
sample, whose wake-up serves both.

The **backup** keeps the loop beating while the IMU is silent, from the power-up on:
an `act::timer::Timer`, started again at each turn that takes data of the IMU and at
each turn of its own. After `BACKUP_PERIOD`
([loop_timings.hpp](../../../cpp/lib/attitude/include/attitude/constants/loop_timings.hpp)),
it asks for a turn, counted by `turnsWithoutSample()` unless data of the IMU came in
the meantime: the turn then takes them as any other. It is on the logical clock, so
that a paused simulation never fires it.

In the estimation, what expires is counted in samples: the logical time is never
compared by hand
([CPP-22](../../../rules/coding-rules/cpp.md#cpp-22-the-logical-time-is-never-compared-by-hand)).
The span between two samples, which the filter turns the drone over, is a
measure and not a timeout. A sample with no values gives no call: the
orientation told before stands, and the next sample turns it over the whole span.
One whose values are not finite is taken the same way: a single one would stay in
the orientation for good.

`AttitudeEstimator` holds the states and the counts of samples, and writes the logs, for
any filter. The filter holds the orientation, with no clock and no log: the tests fly it on
made-up motions, whose true orientation is known.

### The setpoint and the last attitude

The setpoint is a deposit too: the last one wins, whichever of the two kinds it is, and stays
for every turn until the next one. It posts no wake-up, as a turn comes at each sample.
`lastAttitude()` gives a copy of the attitude told last to the listener, `STARTING` before the
first one. Both are copied under the critical section of the deposits, so they are called from
any thread, and not from an interrupt.

A turn reads the cut of the motors before the setpoint. So who gives a setpoint, then
releases the motors, has it in the first thrusts, and never the one before.

### The active object

`attitude` has its active object as [imu](imu.md#the-active-object) has its own: the
program owns it, and starts it once `init()` succeeded. The events, `AttitudeEvent`
([attitude_event.hpp](../../../cpp/lib/attitude/include/attitude/types/attitude_event.hpp)),
are the wake-up of a deposit and the call of the backup, with the number of its
start. The wake-up follows the rule of the data ready of `imu`, its flag included;
the call of the backup, the one of the timers of `imu`. The object holds
`AttitudeManager::QUEUE_CAPACITY` events: every one that can wait, even when the loop
does not keep up, as counted in
[attitude_manager.hpp](../../../cpp/lib/attitude/include/attitude/services/attitude_manager.hpp).

On the flight controller board, the object is an
`act::ao::ActiveObject<AttitudeEvent, AttitudeManager::QUEUE_CAPACITY>`, with a stack
of 4 KB. Its priority is just below the one of the object of `imu`
([ADR-0007](../../decisions/0007-the-control-loop-in-a-thread-of-its-own.md#decision)).

### The filter

A filter makes the orientation from the measures. It is behind an interface,
`AbsAttitudeFilter`
([abs_attitude_filter.hpp](../../../cpp/lib/attitude/include/attitude/services/abs_attitude_filter.hpp)):
it starts, takes each sample with the thrusts that the motors followed until it and with
whether the drone had then taken off, which [the control](#the-control) says, takes each
field, and gives the orientation and the offset of the gyroscope that it learnt. The start and
the compass are the same for every filter, in `TrackedOrientation`
([tracked_orientation.hpp](../../../cpp/lib/attitude/include/attitude/services/tracked_orientation.hpp)).

There are two: the simple one, `ComplementaryFilter`, below, and
[the Kalman filter](#the-kalman-filter).

`ComplementaryFilter`
([complementary_filter.hpp](../../../cpp/lib/attitude/include/attitude/services/complementary_filter.hpp))
is a complementary filter, of the kind of Mahony: the orientation follows the
gyroscope, right over a short time, and is pulled slowly towards what the other
two sensors say, right over a long one.

- **The gravity** corrects the roll and the pitch, while the norm of the
  acceleration is near that of the gravity. Farther, the drone accelerates, and
  the acceleration does not say where up is.
- **The compass** corrects the heading, and nothing else: whatever the field is,
  its correction is a turn around the vertical, so that a disturbed field never
  tilts the drone. A field that cannot be that of the Earth, by its norm or by
  its horizontal part, is refused.
- **The learnt offset** is what the calibration left on the gyroscope. It follows
  the correction of the gravity only. The offset is fixed to the drone: one learnt
  from a wrong field while level would become a tilt once the drone rolls. It is
  learnt only close to the gravity, as a wide gap comes from a wrong start, and is
  held within a bound: beyond it, the calibration is to do again. What is left
  around the vertical is not learnt while the drone stays level, and the compass
  holds the heading against it.

The gravity and the offset have two speeds:

- **fast while the motors are cut**: the drone is on the ground, where the offset is quickly
  learnt, and where one moved by hand is level again in a few seconds;
- **slow in flight**, from the first thrust on: a drone that tilts and accelerates measures
  its thrust, and takes it for the gravity. The nearer the norm is to that of the gravity, the
  more it counts: the whole gain when they are equal, none at the bound.

After a silence of the compass, its first field corrects the heading for
`MOST_FIELD_SPAN` at most, not for the whole silence: the heading comes back at its
own pace, and not all at once. Only a drone that had no north yet takes it at once
([the state of the heading](#the-state-of-the-heading)).

**A second filter may be observed**: the program gives the manager a filter that flies and,
if it wants, another one. The second is given each call that the first is, just after it, with
the same values. Its [angles are published](#the-telemetry), and nothing else reads them: one
that goes wrong, up to values that are not numbers, changes nothing of the flight.

The settings, with what each one is for, are in
[filter_settings.hpp](../../../cpp/lib/attitude/include/attitude/constants/filter_settings.hpp).

### The Kalman filter

`KalmanFilter`
([kalman_filter.hpp](../../../cpp/lib/attitude/include/attitude/services/kalman_filter.hpp))
follows the speed of the drone too. The simple filter takes the acceleration for the gravity,
and is wrong each time that the drone accelerates. This one adds the acceleration up into a
speed, and compares that speed with the one that the drag of the rotors tells: when they differ,
it is the tilt that is off.

It follows nine errors, three each: those of the orientation, of the learnt offset and of the
speed. `ErrorCovariance`
([error_covariance.hpp](../../../cpp/lib/attitude/include/attitude/services/error_covariance.hpp))
holds how sure it is of each one, and how they are tied. The orientation and the speed move at
each sample; the errors are followed, and corrected, once every `UPDATE_SAMPLES`. The mean of
the accelerations measured is then compared with that of the drags calculated at the same
samples: in a flip, the air turns around the drone between two corrections. What is measured
depends on where the drone is:

- **in flight**, from the take-off to the cut: the acceleration across the rotors is that of
  their drag, which gives the speed across. Along the vertical nothing measures the
  speed: it is taken for 0, but for a wide deviation;
- **on the ground**, once the norm of the acceleration has been near that of the gravity for
  `REST_CORRECTIONS` in a row: the speed is 0. A drone cut in the air measures the gravity too,
  for the moment that its rotors take to slow down;
- **else**, in a fall with the motors cut for instance: nothing. The gyroscope alone turns the
  drone, and the errors grow.

The correction never turns the drone around the vertical: the heading is that of the compass, as
for the simple filter, and so is the bound of the learnt offset.

The settings, with what each one is for, are in
[kalman_settings.hpp](../../../cpp/lib/attitude/include/attitude/constants/kalman_settings.hpp).
`DRAG` is that of the simulated drone, and what the filter is worth depends on it
([risks](#risks)).

### The angle loop

Asked for angles, a turn makes rates of them, and the control follows these rates as it does those
asked by a component
([ADR-0011](../../decisions/0011-the-angle-loop-in-attitude.md)). `ratesTowards()`
([rates_towards.hpp](../../../cpp/lib/attitude/include/attitude/utilities/rates_towards.hpp))
does it, from the orientation of the turn. It keeps nothing from a turn to the next:

- **The lean.** It compares up as the drone sees it with up as it should see it, and asks to turn
  from one to the other by the shortest way. The rate is `ANGLE_GAIN` times the angle left, held
  within `MOST_LEVELLING_RATE`. The heading does not count: one that
  [drifts](#the-state-of-the-heading) changes nothing. A drone on its back comes back too.
- **The yaw** is asked around the vertical, and not around the axis Z of the drone, which would take
  the lean with it: on a drone that leans, a part of it is around X and Y. That part follows the yaw
  that the drone flies, and not the one asked: a yaw starts and stops far slower than a roll, and
  the roll would tilt the drone meanwhile, by 27° at the full stick.
- **On the ground**, until the [take-off](#the-control), only the yaw is asked, around Z. The drone
  cannot turn there: on a slope, the motors would push against it to level the drone. Once landed,
  nothing says that it is on the ground: the lean is asked, but the integral of the control
  [fades](#the-control) while the throttle is down.
- **A setpoint that is not finite** is taken as no turn and no throttle.

There is no integral: the one of the control already holds the drone against a torque that lasts. No
derivative either: the control follows the rates fast enough for the angles not to go past. What is
left is the error of [the filter](#the-filter), which the drone follows ([risks](#risks)).

`ANGLE_GAIN` and `MOST_LEVELLING_RATE` are in the settings of the control.

In simulation, on 2026-12-26, on commit `f80faca`, in the two
[sequences](../../process/sequences.md#the-sequences) flown in angle, on the exact state and with the
simple filter: a lean of 30° is taken to 90 % in 0.22 to 0.30 s, and passed by 0.6° at most. The
drone is within 1.0° of level 1 s after the stick is released. In a yaw, up to the 200 °/s asked, a
lean of 30° stays between 29.0 and 30.1°.

In a yaw at the full stick and at the throttle of a hover, its start and its stop included, the lean
is 6° off at most from 30°, and 9° from 55°, for 0.24 s over 5°.

### The control

The control follows angular rates, and does not use the orientation: in rates, one that is off
does not disturb it. Each axis has its PID, with `e` the rate wanted less the rate
measured:

```text
demand = Kp * e + integral of (Ki * e) - Kd * (derivative of the rate measured)
         + the torque of the spin
```

A demand is what each motor adds or takes off, as a share of the most that it gives.

- **The derivative** is that of the rate measured, and not of `e`: a setpoint that
  jumps adds none. It is filtered, as it is mostly noise.
- **The integral** is what holds the drone against a torque that lasts, such as that of the
  drag of the rotors at speed. It is held within a bound, and follows four rules:
  - *It turns back what the drone yaws.* The air keeps coming from the same side of the room: an
    integral fixed to the axes of the drone would push around the wrong ones after a yaw, and the
    lean would be lost. A roll and a pitch leave it as it is. The drag pushes on the rotors, above
    the centre of mass: that of the air from the front still pitches the drone while it rolls.
  - *It waits for the setpoint.* It takes the less, axis by axis, the farther the setpoint is
    from what a slow filter makes of it, and nothing from `FAST_MOVE` on. Without this, it
    takes the delay of the motors at each move of a stick for a torque, and gives it back as a
    turn past the setpoint once the stick stops.
  - *It does not grow* while the demand [does not fit](#the-mix) in the thrusts, nor before the
    throttle has gone once above `TAKE_OFF_THROTTLE`: on the ground the drone cannot turn, and
    would jump at the take-off.
  - *In angle, it fades* while the throttle is under `TAKE_OFF_THROTTLE`, at `LANDED_FADE`: a drone
    that landed off level by a degree, or whose estimate is, is asked for a turn that the ground
    prevents, and its motors would speed up with the throttle at 0. In acro, a stick released asks
    for no turn, and the integral goes on: a flip is made with no throttle.
- **The torque of the spin** is that which a drone that turns around two axes at once needs not
  to turn around the third too: the product of the two rates, by the difference of their
  inertias. It is asked from the rate measured, with no wait for an error.
- **The span** between two samples is measured on their times, as in the filter, and
  counted for `MOST_CONTROL_SPAN` at most: after a silence, nothing says how the rate
  went.
- **A setpoint that is not finite** is taken as no turn and no throttle.

The settings, with what each one is for, are in
[control_settings.hpp](../../../cpp/lib/attitude/include/attitude/constants/control_settings.hpp).
They are those of a typical 5-inch, chosen on a calculated drone, and one set serves the
board and the simulation ([debt](#debt)). The proportional of the yaw is strong for its axis: a
yaw rubs, and the integral, which waits for the setpoint, comes too late to make up for it.

`RateController` has no clock and no log: the tests fly it on a made-up drone, with its
mass, its motors and their delay.

### The mix

`mix()`
([mix.hpp](../../../cpp/lib/attitude/include/attitude/utilities/mix.hpp))
shares the throttle `t` and the demands `x`, `y` and `z`, around the three
[axes](imu.md#the-axes), between the four motors:

| Place       | Thrust          |
| ----------- | --------------- |
| Front right | `t - x - y - z` |
| Rear left   | `t + x + y - z` |
| Front left  | `t + x - y + z` |
| Rear right  | `t - x + y + z` |

- Around X, a positive demand takes the right side down: the left motors push more.
- Around Y, it takes the nose down: the rear motors push more.
- Around Z, it takes the nose to the left: the two motors that turn clockwise push more, as
  the drone is turned the other way than its propellers. Which two is a
  [setting of the motors](motor.md#the-place-of-each-motor), `MotorSpin`. The table has the
  signs of `z` of the simulated drone, whose front right motor turns counterclockwise; the
  drone has the opposite ones.

Each thrust stays between the **idle**, `IDLE_THRUST`, and the
[motor cap](../../specs/glossary.md#domain-terms), `MOTOR_CAP`, both in the settings of the
control: a motor never stops in flight, and the cap is one of the thrust, not of the
command. When the demands do not fit, the one around Z is reduced first, then the two
others together. Then the four thrusts move up or down together. So the drone still rolls
and pitches as asked with the throttle at 0, or at its most.

The demand around Z moves the throttle by `YAW_ROOM` at most. Beyond, it gets what the
throttle leaves between the idle and the cap. A yaw is a small torque for much thrust: at the
throttle of a hover, a yaw given all that it asks would push two motors far up while the two
others are stopped by the idle, and would lift the drone. The price is a slower start of the
fast yaws ([risks](#risks)).

### The state

| State      | Lasts                                                                                              |
| ---------- | -------------------------------------------------------------------------------------------------- |
| `STARTING` | From the start, or from the return of the IMU, until the first orientation.                        |
| `READY`    | From the first orientation until the IMU is lost.                                                  |
| `LOST`     | While the IMU is. The orientation is forgotten: nothing says how the drone turned in the meantime. |

A start gathers `START_SAMPLES` samples that have values, in
[attitude_estimator.hpp](../../../cpp/lib/attitude/include/attitude/services/attitude_estimator.hpp).
Their mean acceleration gives up, and the last field gives the north: the drone
starts at any angle, upside down included. When that mean is too short to say
where up is, the drone falls, and the samples are gathered again.

The drone is expected still during a start, and nothing checks it: a start in
motion gives an orientation that may be off by any angle, `READY` all the same.
On the ground, the motors cut, the roll and the pitch are back within 2° after 6 s of
rest, whenever the motion ends, and the heading within 3° after 15 s. Once the drone
flies, what is left comes back at the slow speed: a third of it after 4 s, two thirds
after 11 s.

### The state of the heading

- `CORRECTED`: the compass corrects it.
- `DRIFTING`: it follows the gyroscope alone. No field was accepted for
  `DRIFTING_SAMPLES` samples, whether the compass is lost, silent or disturbed:
  the three show the same way.

A start with no accepted field takes the nose for the north, and is `DRIFTING`: a
drone with no compass still has its roll and its pitch. The first field accepted
then gives the heading at once. After a heading that was `CORRECTED` once, a
field accepted again brings it back slowly.

### The telemetry

`AttitudeManager` is given a node of
[telemetry](telemetry.md#the-tree-and-its-paths), under which it makes its own,
`attitude`. It publishes the attitude just after the listener is told, with the
same time, and only while the state is `READY`. The setpoint and the thrusts of the
turn come with it, at that time too.

| Group               | Channels                                               | Unit    | Natural rate | Scale  | Offset |
| ------------------- | ------------------------------------------------------ | ------- | ------------ | ------ | ------ |
| `attitude.angles`   | `roll`, `pitch`                                        | `deg`   | 1000 Hz      | 0.01   | 0      |
| `attitude.angles`   | `heading`                                              | `deg`   | 1000 Hz      | 0.01   | 180    |
| `attitude.rate`     | `x`, `y`, `z`                                          | `rad/s` | 1000 Hz      | 0.0011 | 0      |
| `attitude.setpoint` | `x`, `y`, `z`                                          | `rad/s` | 1000 Hz      | 0.0011 | 0      |
| `attitude.setpoint` | `throttle`                                             | None    | 1000 Hz      | 0.0001 | 0      |
| `attitude.thrusts`  | `front_right`, `rear_left`, `front_left`, `rear_right` | None    | 1000 Hz      | 0.0001 | 0      |

What is inside the loop comes at the same time, to tune it:

| Group                  | Channels                              | Unit    | Natural rate | Scale   |
| ---------------------- | ------------------------------------- | ------- | ------------ | ------- |
| `attitude.orientation` | `w`, `x`, `y`, `z`                    | None    | 1000 Hz      | 0.00005 |
| `attitude.offset`      | `x`, `y`, `z`                         | `rad/s` | 1000 Hz      | 0.00001 |
| `attitude.control`     | `p_x`, `p_y`, `p_z`                   | None    | 1000 Hz      | 0.0001  |
| `attitude.control`     | `i_x`, `i_y`, `i_z`, `d_x` to `d_z`   | None    | 1000 Hz      | 0.00002 |
| `attitude.loop`        | `period`, `latency`                   | `us`    | 1000 Hz      | 1       |

- `orientation` is the quaternion, and `offset` what [the filter](#the-filter) learnt of the
  gyroscope.
- `control` has the three terms of [the control](#the-control), each as the demand that it adds
  around the axis, signs included. With the torque of the spin, their sum is the demand given to
  [the mix](#the-mix). They are 0 while the motors are cut, as the control is held at its start.
- `loop` has the time since the attitude before, and that from the sample to the thrusts given to
  `motor`. The first attitude after a loss has no sample. The latency is a measure on the logical
  clock, not a timeout: in simulation, where that clock stands still during a turn, it is 0.

Asked for angles only, the group `attitude.wanted.angles` has them, `roll` and `pitch`, with the
unit, the scale and the signs of `attitude.angles`, and at its time: to compare one with the other.
`attitude.setpoint` holds what the control was given, so the rates of
[the angle loop](#the-angle-loop) then.

With an [observed filter](#the-filter) only, the group `attitude.observed.angles` has its
angles, with the channels and at the time of `attitude.angles`. A turn where it gives no number
publishes none.

The offset of the heading puts 0 to 360° on 16 bits. The angles are calculated only
when their group is on. The thrusts are those given to `motor`: four 0 while the motors
are cut. Those of a turn that tells no attitude, and the stops of a loss, are not
published.

### The logs

Each change is logged once, by `AttitudeEstimator`
([attitude_estimator.cpp](../../../cpp/lib/attitude/src/services/attitude_estimator.cpp)):
starting, ready and with which heading, the heading corrected again, at info;
lost, and the heading that drifts, at warning. A heading that drifts says why the
last field was refused, or that none came. Why the IMU or the compass is lost is in
the [logs of imu](imu.md#the-logs).

Two failures are logged at their first occurrence since the IMU is `MEASURING`, and
not at the next ones, at warning: samples that are not finite, and a start that finds
no gravity. So is an observed filter that gives no number, once for each start.

## Debt

- The state of the drone holds no altitude, no speed and no position. TBD;
  blocked by the barometer and the [gps](../logical-components.md#components),
  which the filter does not take yet. Each will leave a [deposit](#the-loop), with no
  wake-up.
- The settings of the filter and of the control are constants. TBD: tuned from the
  ground; blocked by `params`, which does not exist yet.
- The settings of the filter were chosen on made-up motions, on records of the board turned by hand
  and on flights in simulation, and those of the control on a calculated drone and on these
  flights. The torque of the spin, `SPIN_GAINS`, is that of the inertias and of the motors of the
  simulated drone, and `DRAG`, of the Kalman filter, that of its rotors. TBD: those of a flight;
  blocked by a drone that flies.

## Rules not followed

None.

## Risks

- **A setpoint that is not renewed** holds for good: the loop does not look at its age.
  What gives it is to cut the motors once it has lost the pilot.
- **The angles are those of the estimate.** In angle, the drone levels on what the filter takes for
  the vertical: what the estimate is off, the drone leans by, and it slides. The errors below count
  more than in rates, where the pilot corrects them without a thought.
- **The gain of the angles** counts on a control that follows the rates fast. With slower motors, or
  a heavier drone, `ANGLE_GAIN` makes the drone swing around the angle asked.
- **A drone landed in angle** pushes to level itself until the motors are cut: the loop does not
  know that it is on the ground. In simulation, on a drone that did not leave the ground, the
  throttle just above `TAKE_OFF_THROTTLE` for 0.2 s then at 0, the fastest motor is after 6 s at 3 %
  on the flat, at 11 % on a slope of 10°, and at 18 % on one of 20°, whose low side it lifts: a
  hover takes 14 %. A drone on its side pushes as much as it can. The pilot cuts as soon as it has landed.
- **A drone that hovers near `TAKE_OFF_THROTTLE`**, lighter or stronger, would not level itself
  until the throttle goes above it once, and would lose its integral in flight under it.
- **The last thrusts** are given again at each turn with no new sample, with no limit of time:
  while the attitude stays `READY`, the loop does not look at how long `imu` has been silent.
- **The field of the motors.** Their currents make a field of their own, which
  changes with the throttle: the heading may be wrong in flight, until it is
  measured with the motors on. The roll and the pitch are safe, as the compass
  never corrects them.
- **An acceleration with a small tilt.** Under about 18° of tilt with the altitude
  held, the thrust has a norm close to that of the gravity, and is taken for it. It is at
  its worst about 10°: with no drag, 10° held are off by 0.7° after 1 s, 3° after 5 s and 6°
  after 10 s. The drag of the air makes it less. Every filter of this kind has it; the speed
  of a GPS corrects it.
- **A turn at the throttle of a hover.** The thrust then has the norm of the gravity
  whatever the tilt, and is taken for it, by up to 6° in a second. In simulation, two rolls
  then two flips in a row leave the vertical within 2° for the simple filter.
- **A drone armed too soon** flies with an offset left on its gyroscope: in flight, the simple
  filter learns it slowly. In simulation, armed 1 s after the start, its tilt is up to 3.1° off,
  the most of the [flights played](../../process/sequences.md), and 2.3° in a hover, which slides
  by 16 m in 20 s. Armed after 15 s, it is 0.9° off at most once the drone rests level.
- **A fast yaw starts and stops slowly** at a low throttle, as [the mix](#the-mix) keeps the drone
  from climbing much: the torque around Z is then held at the one of `YAW_ROOM`. In simulation, at
  the throttle of a hover, the largest rate, 440 °/s, is reached to 90 % after 0.33 s, and stopped
  to 90 % after 0.23 s. The drone still climbs a little, by 1.4 m/s for two such yaws and their
  stops.
- **The drag of the Kalman filter** must be that of the drone. In simulation, a drag taken for
  half of what it is leaves the tilt up to 19° off, and one taken for its double up to
  13°, against 3° with the exact one.
- **The wind** is not known of the Kalman filter: it measures the speed in the air and takes it for
  that in the room. A gust is taken for a tilt, for a time. The simulation has no wind.
- **The offset of the accelerometer** is not learnt by the Kalman filter. It is what makes its
  largest gap in simulation, 3.1°, as the drone climbs fast, and an offset learnt wrong around the
  vertical in quick changes of side: the drone then yaws by 0.9 °/s with none asked.
- **A long fall**, the motors on, misleads the Kalman filter for a time, as it counts on a drone that
  climbs or falls for a while only. On a calculated drone, 4 s on its side at the throttle of a
  hover make a tilt 6° off, back within 2° in 5 s.
- **A landing on a slope**, the motors left at the idle, is still a flight for the Kalman filter, up
  to the cut: it takes the slope for a drag. On a calculated drone, a slope of 5° taken for a
  flight makes a tilt 14° off.
- **No filter takes over from the other**: one that goes wrong in flight keeps the drone.
- **A turn at speed** is less exact, by the drag of the rotors: in simulation, at 13 m/s, a roll at
  200 °/s goes 11 % past the rate asked, and its stop makes the drone yaw by 16 °/s for a moment.
- **A drone powered on in the hand**, then put down and armed at once, may be several
  degrees off, and nothing tells it ([the state](#the-state)).
- **The vibrations of the motors** are not measured. They may take the acceleration
  out of what is accepted as the gravity: the roll and the pitch would then follow
  the gyroscope alone, and nothing tells it.
- **A calibration that is off** shows in nothing but a wrong attitude. An offset of
  0.5 °/s left on each axis of the gyroscope makes up to 5.5° of error in turns. A
  board turned around the vertical in the drone gives a heading off by that angle
  ([risks of imu](imu.md#risks)).
- **A start near metal** gives a wrong heading, `CORRECTED` all the same when the
  field looks like that of the Earth. It turns to the north once away.
- **The north is magnetic**: its difference with the true one, which changes with
  the place, is not corrected. It will count to follow a position.
- **A loss of the IMU that the loop does not see.** A change of state written over by
  the next one is safe, as each sample carries the state. But a loss written over once
  the IMU is back leaves nothing: the attitude stays `READY`, and the next sample
  turns the drone over the gap at one rate. It takes a loop late by 100 ms, the
  `RETRY_DELAY` of [imu](imu.md#the-state-machine).
- **The name `attitude`** is narrow once an altitude or a position is held: by another
  service here, or by a component above that gives `attitude` its setpoint. TBD;
  blocked by the first of them to be held.
