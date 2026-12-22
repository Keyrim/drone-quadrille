# attitude-estimation <!-- omit from toc -->

Read by: anyone who uses the attitude of the drone, or who changes how it is
calculated.
Changed: when the realisation of `attitude-estimation` changes, after the
owner's approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
- [Variants](#variants)
- [Inside](#inside)
  - [The call](#the-call)
  - [The filter](#the-filter)
  - [The state](#the-state)
  - [The state of the heading](#the-state-of-the-heading)
  - [The logs](#the-logs)
- [Debt](#debt)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)

## Code

[`cpp/lib/attitude_estimation`](../../../cpp/lib/attitude_estimation): the
orientation of the drone and its angular rates, from the measures of
[imu](imu.md). A component uses it through `AttitudeManager`
([attitude_manager.hpp](../../../cpp/lib/attitude_estimation/include/attitude_estimation/services/attitude_manager.hpp)):
it is the listener that the program gives to `imu`, and is itself given one,
`AbsAttitudeListener`
([abs_attitude_listener.hpp](../../../cpp/lib/attitude_estimation/include/attitude_estimation/services/abs_attitude_listener.hpp)),
which receives one model, `AttitudeData`
([attitude_data.hpp](../../../cpp/lib/attitude_estimation/include/attitude_estimation/models/attitude_data.hpp)):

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
([angles_of.hpp](../../../cpp/lib/attitude_estimation/include/attitude_estimation/utilities/angles_of.hpp))
turns it into the [angles](../concepts.md#axes) that a person reads, for the
logs and the ground.

`AttitudeManager::init()` starts nothing, as everything runs in the calls of
`imu`, and returns `true`. The program calls it before it starts `imu`.

## Variants

None: the same code runs on every node, and is tested on the laptop. It knows
neither the IMU nor the board: `imu` gives its measures calibrated, in the axes
of the drone.

`attitude-estimation` is not in the program `flight-controller` yet: it joins it
with `imu`. It runs in its test program, `attitude-board-check`, described in
[tests](../../process/tests.md#manual-tests).

## Inside

### The call

`attitude-estimation` has no thread, no queue and no timer. `imu` calls it at
each sample, in the thread of its object; it calculates, then calls its own
listener in the same call. So the attitude is as fresh as the sample it is made
from, and the control loop will run on that call
([the beat of imu](imu.md#the-beat)).

What expires is counted in samples: the logical time is never compared by hand
([CPP-22](../../../rules/coding-rules/cpp.md#cpp-22-the-logical-time-is-never-compared-by-hand)).
The span between two samples, which the filter turns the drone over, is a
measure and not a timeout. A sample with no values gives no call: the
orientation told before stands, and the next sample turns it over the whole span.
One whose values are not finite is taken the same way: a single one would stay in
the orientation for good.

`AttitudeManager` holds the states and the counts, and writes the logs.
`AttitudeFilter`
([attitude_filter.hpp](../../../cpp/lib/attitude_estimation/include/attitude_estimation/services/attitude_filter.hpp))
holds the orientation, with no clock and no log: the tests fly it on made-up
motions, whose true orientation is known.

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
[filter_settings.hpp](../../../cpp/lib/attitude_estimation/include/attitude_estimation/constants/filter_settings.hpp).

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
[attitude_manager.hpp](../../../cpp/lib/attitude_estimation/include/attitude_estimation/services/attitude_manager.hpp).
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

### The logs

Each change is logged once, by `AttitudeManager`
([attitude_manager.cpp](../../../cpp/lib/attitude_estimation/src/services/attitude_manager.cpp)):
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
  which the filter does not take yet.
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
