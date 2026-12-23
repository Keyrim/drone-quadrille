# attitude <!-- omit from toc -->

Read by: anyone who uses the attitude of the drone, or who changes how it is
calculated.
Changed: when the realisation of `attitude` changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
- [Variants](#variants)
- [Inside](#inside)
  - [The loop](#the-loop)
  - [The active object](#the-active-object)
  - [The filter](#the-filter)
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
logs and the ground.

The manager owns the services that the loop calls:

- `AttitudeEstimator`
  ([attitude_estimator.hpp](../../../cpp/lib/attitude/include/attitude/services/attitude_estimator.hpp))
  makes the attitude from the measures;
- the control, which makes the thrust wanted of each motor, given to [motor](motor.md),
  from a setpoint and that attitude. TBD; blocked by `flight`, which does not exist yet.

`AttitudeManager::init()` returns `true`: nothing in it can fail. The program calls
it before it starts the object of `attitude` and that of `imu`. When it stops, it
stops the timers before the object of `attitude`: a [backup](#the-loop) that fires
once the object is stopped is refused, which is an assertion, as in `imu`.

## Variants

None: the same code runs on every node, and is tested on the laptop. It knows
neither the IMU nor the board: `imu` gives its measures calibrated, in the axes
of the drone. The program gives it its thread, an
[active object](#the-active-object), and the timer managers of its clocks,
`time::Clocks` ([time](time.md)).

The program `flight-controller` runs `attitude` on the board and in simulation, and
gives it a `NullAttitudeListener`: the attitude is only published. TBD: what takes
it; blocked by `flight`.

The test programs of `attitude` are `attitude-board-check` on the board and
`attitude-sim-check` in simulation, against the exact attitude, described in
[tests](../../process/tests.md#manual-tests).

## Inside

### The loop

The control loop makes a turn at each sample of the IMU, in a thread of its own
([ADR-0007](../../decisions/0007-the-control-loop-in-a-thread-of-its-own.md)):

1. `imu` calls the manager, in the thread of `imu`. The manager keeps the data, the
   **deposit**, and posts a wake-up to its [active object](#the-active-object).
   Nothing is calculated in that call.
2. In the thread of `attitude`, the turn takes the deposits that are new. It gives
   the estimator the sample, or the change of state, then the field of the compass,
   read in the step of that sample or before.
3. At the end of the turn, the manager tells its listener the attitude that the
   estimator made, if any, then [publishes](#the-telemetry) it.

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

`AttitudeEstimator` holds the states and the counts of samples, and writes the logs.
`AttitudeFilter`
([attitude_filter.hpp](../../../cpp/lib/attitude/include/attitude/services/attitude_filter.hpp))
holds the orientation, with no clock and no log: the tests fly it on made-up
motions, whose true orientation is known.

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

A complementary filter, of the kind of Mahony: the orientation follows the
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

The gravity and the offset have two speeds: fast after a start, where the drone is
still on the ground and the offset is quickly learnt; then slow, as a drone that
tilts and accelerates measures its thrust, and takes it for the gravity.

After a silence of the compass, its first field corrects the heading for
`MOST_FIELD_SPAN` at most, not for the whole silence: the heading comes back at its
own pace, and not all at once. Only a drone that had no north yet takes it at once
([the state of the heading](#the-state-of-the-heading)).

The settings, with what each one is for, are in
[filter_settings.hpp](../../../cpp/lib/attitude/include/attitude/constants/filter_settings.hpp).

A Kalman filter would weigh each sensor by its uncertainty and take the barometer
and the GPS in the same calculation, for much more code and settings. It brings
little until there is a position to hold, and can replace this one behind the same
interface.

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
How long the filter takes to bring it back depends on when the motion ends:

- within about 4 s of the start, the roll and the pitch are back within 2° after 6 s,
  and the heading within 3° after 15 s;
- later, the fast speed is over soon or already: after 10 s of motion, the roll and
  the pitch take 13 s from 30° off, and 26 s from 150°.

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
same time, and only while the state is `READY`.

| Group             | Channels        | Unit    | Natural rate | Scale  | Offset |
| ----------------- | --------------- | ------- | ------------ | ------ | ------ |
| `attitude.angles` | `roll`, `pitch` | `deg`   | 1000 Hz      | 0.01   | 0      |
| `attitude.angles` | `heading`       | `deg`   | 1000 Hz      | 0.01   | 180    |
| `attitude.rate`   | `x`, `y`, `z`   | `rad/s` | 1000 Hz      | 0.0011 | 0      |

The offset of the heading puts 0 to 360° on 16 bits. The angles are calculated only
when their group is on.

### The logs

Each change is logged once, by `AttitudeEstimator`
([attitude_estimator.cpp](../../../cpp/lib/attitude/src/services/attitude_estimator.cpp)):
starting, ready and with which heading, the heading corrected again, at info;
lost, and the heading that drifts, at warning. A heading that drifts says why the
last field was refused, or that none came. Why the IMU or the compass is lost is in
the [logs of imu](imu.md#the-logs).

Two failures are logged at their first occurrence since the IMU is `MEASURING`, and
not at the next ones, at warning: samples that are not finite, and a start that finds
no gravity.

## Debt

- The state of the drone holds no altitude, no speed and no position. TBD;
  blocked by the barometer and the [gps](../logical-components.md#components),
  which the filter does not take yet. Each will leave a [deposit](#the-loop), with no
  wake-up.
- The settings are constants. TBD: tuned from the ground; blocked by `params`,
  which does not exist yet.
- The settings were chosen on made-up motions and on records of the board turned by
  hand. TBD: those of a flight; blocked by a drone that flies.

## Rules not followed

None.

## Risks

- **The field of the motors.** Their currents make a field of their own, which
  changes with the throttle: the heading may be wrong in flight, until it is
  measured with the motors on. The roll and the pitch are safe, as the compass
  never corrects them.
- **An acceleration with a small tilt.** Under about 18° of tilt with the altitude
  held, the thrust has a norm close to that of the gravity, and is taken for it:
  with no drag, 15° held are off by about 3° after 1 s, and 5° after 2 s. The drag
  of the air makes it less. Every filter of this kind has it; the speed of a GPS
  corrects it. In the first 10 s after a start, at the fast speed, it is worse: 9°
  after 1 s, and 13° after 2 s. Nothing here keeps the drone on the ground meanwhile.
- **A drone powered on in the hand**, then put down and armed at once, may be several
  degrees off, and nothing tells it ([the state](#the-state)).
- **The vibrations of the motors** are not measured. They may take the acceleration
  out of what is accepted as the gravity: the roll and the pitch would then follow
  the gyroscope alone, and nothing tells it.
- **A calibration that is off** shows in nothing but a wrong attitude. An offset of
  0.5 °/s left on each axis of the gyroscope makes up to 4° of error in turns. A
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
