# flight <!-- omit from toc -->

Read by: anyone who changes what arms the drone, what cuts its motors or what the sticks ask
for, who takes the state of the flight, or who gives `flight` to a program.
Changed: when the realisation of `flight` changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
  - [What goes in, what goes out](#what-goes-in-what-goes-out)
  - [What the listener is told](#what-the-listener-is-told)
- [Variants](#variants)
- [Inside](#inside)
  - [The active object](#the-active-object)
  - [The events](#the-events)
  - [The arming](#the-arming)
  - [The states](#the-states)
  - [The mode](#the-mode)
  - [The cuts](#the-cuts)
  - [The sticks](#the-sticks)
  - [The telemetry](#the-telemetry)
  - [The logs](#the-logs)
- [Debt](#debt)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)

## Code

[`cpp/lib/flight`](../../../cpp/lib/flight): what lets the motors turn. It
[arms](#the-arming) the drone on a gesture of the pilot, [cuts](#the-cuts) its motors, and
while the drone is armed, turns [the sticks](#the-sticks) into what
[attitude](attitude.md) is asked. It flies in two [modes](../../specs/scenarios/flight.md#modes),
acro and angle, of which the pilot [chooses one](#the-mode) before arming. A program uses it
through `FlightManager`
([flight_manager.hpp](../../../cpp/lib/flight/include/flight/services/flight_manager.hpp)).

### What goes in, what goes out

`FlightManager` is a listener of [rc](rc.md#what-it-gives), and has a thread, that of
[its active object](#the-active-object). What comes from outside is turned into
[events](#the-events), which go through a queue to [a table](#the-states), which decides. The sticks
take a path of their own:

```text
rc ------- switches, link --+
attitude -- state, tilt ----+--> FlightInbox --> queue --> FlightManager --> release, cut --> motor
motor ---- its own cuts ----+    (translates)              (the table decides)
                                                                 |
                                                                 | start in a mode, stop
                                                                 v
rc ------- sticks ----------------------------------------> PilotReference --> setpoint --> attitude
```

- **What happens is an event**: each one counts, in order, and says all that is needed: nothing is
  read again when it is taken. Everything is decided in the thread of the object, one event after the
  other.
- **The sticks are a signal**: only the last ones count. They go straight to `attitude`, in the
  thread of `rc`, by [a service of their own](#the-sticks), and wake nothing.

| State    | At each frame                                                                         | At an event                              |
| -------- | ------------------------------------------------------------------------------------- | ---------------------------------------- |
| Disarmed | Keeps [the sticks](#the-sticks).                                                      | Changes nothing, or [arms](#the-arming). |
| Armed    | Gives `attitude` the setpoint of [the sticks](#the-sticks), in [the mode](#the-mode). | Changes nothing, or [cuts](#the-cuts).   |

`FlightInbox`
([flight_inbox.hpp](../../../cpp/lib/flight/include/flight/services/flight_inbox.hpp)), the listener
of `attitude`, is what [posts the events](#the-events). `flight` gives `attitude` a setpoint, calls
`release()` and `cut()` of [motor](motor.md#the-motor-cut), and the inbox reads its count
`ownCuts()`. None of these calls waits for the loop of `attitude`.

In a program that flies, nothing else calls `release()`: what `flight` refuses does not turn. `motor`
[starts cut](motor.md#the-motor-cut), so there is nothing to cut before the first arming.

`init()` opens the inbox, and returns `true`: nothing in it can fail. Before it, nothing is posted,
and nothing arms. The program makes the inbox once `motor` is started, and gives it to `attitude`,
which needs its listener first. It calls `init()` once `attitude` is started, then starts the object
of `flight`, then that of `rc`.

### What the listener is told

`FlightManager` is given a listener, `AbsFlightListener`
([abs_flight_listener.hpp](../../../cpp/lib/flight/include/flight/services/abs_flight_listener.hpp)),
which receives one model, `FlightData`
([flight_data.hpp](../../../cpp/lib/flight/include/flight/models/flight_data.hpp)): whether the
drone is armed, ready to arm, or not ready, and then the first condition missing, in this order:

| Condition    | Missing while                                                                                       |
| ------------ | --------------------------------------------------------------------------------------------------- |
| `RADIO`      | The radio is not `RECEIVING`.                                                                       |
| `ATTITUDE`   | The attitude is not `READY`.                                                                        |
| `ARM_SWITCH` | The arm switch is on, and the drone disarmed: it must go off before a [fresh gesture](#the-arming). |
| `THROTTLE`   | The throttle is not low.                                                                            |
| `TILT`       | The drone is not about level.                                                                       |

What is told comes from what arms, [the state of the table](#the-states) and `ArmingConditions`: the
drone is told ready when the last frame, with the arm switch on, would arm it. A switch left on after
a cut or a refusal is a condition missing for this reason: every other condition may hold, and
nothing arms.

It is told once by `init()`, the radio missing, then at each change only, in the thread of the
object of `flight`, once the motors are cut or released.

## Variants

None: the same code runs on every node, and is tested on the laptop, over the true `attitude`
and `motor`. It does not know whether the drone is simulated.

The program `flight-controller` runs `flight` as the listener of `rc`, on the board and in
simulation. On the board, `rc` reads the [receiver](rc.md#variants), and the object of `flight` is
[a thread](#the-active-object). In simulation, `rc` reads the [USB radio](rc.md#the-usb-radio) or a
[script](rc.md#the-scripted-radio), and the object is run by [the steps](sim.md#the-step). The
listener there is a `NullFlightListener`: a simulated drone shows its state by its telemetry only.

## Inside

### The active object

`FlightManager` is the handler of an active object that the program declares and gives to the inbox.
At each event, in this order, it keeps what the event says in `ArmingConditions`
([arming_conditions.hpp](../../../cpp/lib/flight/include/flight/services/arming_conditions.hpp)),
gives the event to [the table](#the-states), tells the listener if something changed, and
[publishes](#the-telemetry).

The object holds `FlightManager::QUEUE_CAPACITY` events, 14, the longest burst:

| Events | Of what                                                                                                                             |
| ------ | ----------------------------------------------------------------------------------------------------------------------------------- |
| 5      | The switches of the frames that `rc` tells in one turn, [`MOST_FRAMES_A_TURN`](rc.md#the-frames), and of 1 more that came meanwhile |
| 1      | The link lost                                                                                                                       |
| 3      | The attitude lost, starting, then ready                                                                                             |
| 2      | The drone level, then not                                                                                                           |
| 1      | A cut of `motor`                                                                                                                    |
| 1      | The state to publish                                                                                                                |
| 1      | The event being handled                                                                                                             |

It is enough while `flight` keeps up, a burst handled before the next one. **A post refused is an
assertion**: a loss of the radio dropped in silence would leave the drone armed. Only the state to
publish may be dropped, as the next one says the same.

On the flight controller board, the object is an
`act::ao::ActiveObject<FlightEvent, FlightManager::QUEUE_CAPACITY>`, with a stack of 4 KB. Its
priority is that of `rc`, below the control loop.

### The events

`FlightInbox` compares what it is told with what it was told before, and posts what has changed. It
decides nothing, and does not know whether the drone is armed. The events are in
[flight_event.hpp](../../../cpp/lib/flight/include/flight/types/flight_event.hpp):

| Event              | From the thread of | Posted when                                                                                             |
| ------------------ | ------------------ | ------------------------------------------------------------------------------------------------------- |
| `SwitchesChanged`  | `rc`               | The arm switch, the mode switch or the low throttle changes. The first frame of a link always posts it. |
| `LinkDown`         | `rc`               | The radio is lost.                                                                                      |
| `AttitudeReady`    | `attitude`         | The attitude becomes `READY`.                                                                           |
| `AttitudeNotReady` | `attitude`         | It changes to another state, which the event carries.                                                   |
| `LevelChanged`     | `attitude`         | The drone becomes about level, or is not any more.                                                      |
| `MotorsCut`        | `attitude`         | `motor` has [cut by itself](motor.md#the-motor-cut).                                                    |
| `PublishDue`       | The timers         | [The state](#the-telemetry) is to be published again.                                                   |

- **No event says that the link is up**: the first switches of a link do. `rc` always tells a loss
  before the next link.
- **The tilt has a margin**: the drone is no longer level from `ARMING_TILT_LIMIT`, 25°, and is again
  under `LEVEL_AGAIN_TILT`, 23°. The control loop looks at it at each turn: with one limit, a tilt that
  shakes around it would fill the queue. With no orientation, the last answer stays.
- **The tilt is posted before `AttitudeReady`** when both change in one turn, so that an attitude is
  never taken with the tilt of before.
- **A cut of `motor` is seen by a count**, not by asking whether the motors are cut: a cut made in the
  very turn of the release would not be seen otherwise.
- **Nothing is posted until `init()` opens the inbox**: `attitude` runs before `flight` does, or
  without it when it does not start, and nobody would empty the queue.

What comes from `attitude` and `motor` is looked at in the control loop, at each attitude told: nothing
there waits nor logs.

### The arming

The drone arms on a **fresh gesture**: a frame with the arm switch on, just after one with it
off, with no loss of the link between the two. So a switch that is already on
must go off first, at the start as after a cut, a refusal or a loss of the radio. An off seen
before a loss does not count: the switch may have moved while no frame came.

As the frame that ends the gesture is taken, three conditions hold, looked at in this order:

| Condition                | Limit                              | Why                                                              |
| ------------------------ | ---------------------------------- | ---------------------------------------------------------------- |
| The attitude is `READY`  |                                    | With no angular rate, `attitude` cannot control the drone.       |
| The throttle is low      | The one of [rc](rc.md#the-scaling) | The drone must not jump as it arms.                              |
| The drone is about level | [25°, then 23°](#the-events)       | On its side or on its back, its propellers would hit the ground. |

The limits of the tilt are strict, and in
[arming_limits.hpp](../../../cpp/lib/flight/include/flight/constants/arming_limits.hpp). When a
condition is missing, nothing changes, and the first one missing is [logged](#the-logs). The
gesture is used up: a condition met later does not arm, the switch still on.

To arm, `flight` gives the setpoint of the last sticks first, those of the frame or of one that came
just after, then releases the motors. In this order, the first thrusts are those of these sticks, and
never those of the flight before
([attitude](attitude.md#the-setpoint-and-the-last-attitude)).

### The states

The arming is a table of transitions, `FlightTransitions`
([flight_transitions.hpp](../../../cpp/lib/flight/include/flight/services/flight_transitions.hpp)),
which Boost.SML runs ([ADR-0013](../../decisions/0013-the-state-machine-of-flight-in-boost-sml.md)).
`FlightManager` gives it the events, and `FlightActions`
([flight_actions.hpp](../../../cpp/lib/flight/include/flight/services/flight_actions.hpp)) does what
the transitions ask. The three states:

| State              | Meaning                                                                               |
| ------------------ | ------------------------------------------------------------------------------------- |
| `SwitchNotSeenOff` | Disarmed. The arm switch must go off first. It is the state at the start.             |
| `SwitchSeenOff`    | Disarmed. The arm switch was off at the last frame: put on, it makes a fresh gesture. |
| `Armed`            | The motors are released.                                                              |

For a state and [an event](#the-events), the first line whose condition holds is taken:

| From               | Event              | Condition                       | What is done           | To                 |
| ------------------ | ------------------ | ------------------------------- | ---------------------- | ------------------ |
| `SwitchNotSeenOff` | `SwitchesChanged`  | Switch off                      |                        | `SwitchSeenOff`    |
| `SwitchSeenOff`    | `SwitchesChanged`  | Switch on, no condition missing | Setpoint, release, log | `Armed`            |
| `SwitchSeenOff`    | `SwitchesChanged`  | Switch on                       | Log what is missing    | `SwitchNotSeenOff` |
| `SwitchSeenOff`    | `LinkDown`         |                                 |                        | `SwitchNotSeenOff` |
| `Armed`            | `SwitchesChanged`  | Switch off                      | Cut, log               | `SwitchSeenOff`    |
| `Armed`            | `LinkDown`         |                                 | Cut, log               | `SwitchNotSeenOff` |
| `Armed`            | `AttitudeNotReady` |                                 | Cut, log               | `SwitchNotSeenOff` |
| `Armed`            | `MotorsCut`        |                                 | Cut, log               | `SwitchNotSeenOff` |

An event with no line changes no state: the mode switch moved in flight, for instance. Each line that
leaves `Armed` stops [the sticks](#the-sticks) too, between the cut and the log.

### The mode

The mode is acro or angle, that of the [mode switch](rc.md#the-scaling) at the frame that ends the
gesture. It stays until the drone is disarmed: the switch moved in flight changes nothing, and the
next arming takes it as it is then. The conditions of the arming are the same in the two modes,
and so are the cuts.

`flight` asks `attitude` for rates in acro, and for angles in angle, which
[attitude](attitude.md#the-angle-loop) turns into rates
([ADR-0011](../../decisions/0011-the-angle-loop-in-attitude.md)). Armed, the drone idles in the two
modes until the throttle goes up. Landed, it idles again in acro only: in angle, it
[pushes to level itself](attitude.md#risks) on a slope, so the pilot disarms as soon as it has
landed.

### The cuts

Once armed, four things disarm the drone, and nothing else does:

| What                        | Seen                                                                                                     |
| --------------------------- | -------------------------------------------------------------------------------------------------------- |
| The arm switch is off       | At the first frame that says so.                                                                         |
| The radio is lost           | When `rc` tells it, after its [loss timeout](rc.md#the-link-and-its-loss).                               |
| `motor` has cut by itself   | At the turn of the control loop that cuts, [after a silence](motor.md#the-motor-cut).                    |
| The attitude is not `READY` | At the turn of the control loop that loses it, which [stops the motors](attitude.md#the-loop) by itself. |

Each is [an event](#the-events), kept in the queue until `flight` takes it. `attitude` turns the motors
again by itself once it is `READY`: a loss that is over before `flight` takes it, its thread late,
still disarms.

To disarm, `flight` cuts the motors first, then stops giving the sticks, then logs it: nothing
delays the cut.

The radio and the attitude make the
[motor cut](../../specs/scenarios/failsafe.md#prerequisite-lost) of acro and of angle. Neither the
tilt nor the throttle cuts: upside down with the throttle at 0 is a normal move of acro. In angle,
the tilt will ([debt](#debt)).

`flight` is the one that cuts when the pilot is lost: a setpoint holds in `attitude` until the
next one, however old it is.

While the drone is disarmed, nothing is cut again: the motors stay cut until a release, and only the
arming releases them. Something else that released them, which no program that flies has, would turn
them.

### The sticks

`PilotReference`
([pilot_reference.hpp](../../../cpp/lib/flight/include/flight/services/pilot_reference.hpp)), a
service of `FlightManager`, keeps the sticks of the last frame, and gives `attitude` their setpoint
while it is started. It decides nothing:

| Call      | When                       | What it does                                                             |
| --------- | -------------------------- | ------------------------------------------------------------------------ |
| `take()`  | At each frame              | Keeps the sticks and, once started, gives their setpoint.                |
| `start()` | At the arming, in its mode | Gives the setpoint of the last sticks, then lets `take()` give the next. |
| `stop()`  | At the disarming           | Gives nothing more: `attitude` keeps the last setpoint, the motors cut.  |

`take()` is called in the thread of `rc`, and the two others in that of `flight`. A mutex holds the
mode, the last sticks and the setpoint given, `setSetpoint()` included. Given outside it, a
setpoint made in acro could reach `attitude` after the start of a flight in angle, and stay until
the next frame. The motors are not under it: a cut waits for nothing.

**In acro**, `setpointOf()`
([setpoint_of.hpp](../../../cpp/lib/flight/include/flight/utilities/setpoint_of.hpp)) makes the
setpoint of a frame. The rate of an axis, for a stick `s` from -1 to 1, is on the curve that
Betaflight calls "actual rates":

```text
rate = centre * s + (most - centre) * s * |s|
```

It is soft near the center, to aim, and fast at the end, to flip. Each axis has its two
constants, in
[stick_rates.hpp](../../../cpp/lib/flight/include/flight/constants/stick_rates.hpp): those that
Betaflight gives by default, the same for the three.

| Stick | 10 %   | 50 %    | 100 %   |
| ----- | ------ | ------- | ------- |
| Rate  | 13 °/s | 185 °/s | 670 °/s |

The signs, in the [axes](imu.md#the-axes) of the drone:

| Stick          | What the drone does | The rate          |
| -------------- | ------------------- | ----------------- |
| Roll, right    | Right side down     | Positive around X |
| Pitch, forward | Nose down           | Positive around Y |
| Yaw, right     | Nose to the right   | Negative around Z |

**In angle**, `angleSetpointOf()`, beside it, makes it. The signs are the same, with leans in the
place of rates:

- **The roll and the pitch** ask for a lean in proportion to the stick, up to `MOST_ANGLE`, 55°, at
  its end. The two together ask for 55° at most too, in their direction: each at its end, they would
  make 71°. Released, they ask for the drone to be level.
- **The yaw** asks for a rate, on the curve of acro, but around the vertical and not around the axis
  Z of the drone: the nose turns, and the lean stays.

In the two modes, there is no dead band, and the throttle has no curve: it is the thrust wanted, as
`attitude` takes it. Nothing holds the altitude: a drone that leans needs more of it.

### The telemetry

`FlightManager` is given a node of [telemetry](telemetry.md#the-tree-and-its-paths), under which
it makes its own, `flight`:

| Group          | Channels                                         | Unit | Natural rate | Scale | Offset |
| -------------- | ------------------------------------------------ | ---- | ------------ | ----- | ------ |
| `flight.state` | `armed`, 1 when the drone is, else 0             | None | 10 Hz        | 1     | 0      |
| `flight.state` | `angle`, 1 when the drone flies in angle, else 0 | None | 10 Hz        | 1     | 0      |

It is published once each [event](#the-events) is taken, and 10 times a second while none comes, by
`PublishDue`: a ground that comes late, or that lost a sample, knows the state within a tenth of a
second, the radio lost or not. The time of a sample is that of the logical clock as it is published.
One thread publishes, that of the object: the samples are in the order of their times.

`angle` is the mode of the flight: it is 0 while the drone is disarmed. What the mode switch asks for
then is in [`rc.commands`](rc.md#the-telemetry).

Asked at its natural rate, the group keeps every sample. Asked at less, `telemetry` keeps one a period:
a change then shows at the next one.

### The logs

As built, in
[flight_actions.cpp](../../../cpp/lib/flight/src/services/flight_actions.cpp), one line at each
change and none at each frame:

| What                                    | Logged                                                     |
| --------------------------------------- | ---------------------------------------------------------- |
| The drone arms                          | One info: `armed in acro` or `armed in angle`.             |
| A fresh gesture is refused              | One warning: `not armed`, and the first condition missing. |
| The drone disarms                       | One info: `disarmed`, and why.                             |
| The switch is on, with no fresh gesture | Nothing.                                                   |

Why the radio or the IMU is lost is in the logs of [rc](rc.md#the-logs) and of
[imu](imu.md#the-logs).

## Debt

The real drone is not fit to fly. Its first flight is blocked by the motor cut on a crash and the
reset of a [stuck processor](esc.md#risks), the disarming by itself, the battery as a condition of
the arming, `estop`, a try of the radio that comes back in range ([risks](#risks)), and, measured
or tuned on the real drone, its thrust curve and the lowest command of its motors on its battery
([motor](motor.md#debt)) and its gains ([attitude](attitude.md#debt)).

What the [specs](../../specs/scenarios/scenarios.md) ask, and is not here:

- The other [modes](../../specs/scenarios/flight.md#modes), their choice, and the
  [fallback modes](../../specs/scenarios/failsafe.md#fallback-modes). TBD; blocked by the first
  flights in acro.
- The [motor cut](../../specs/scenarios/failsafe.md) on a crash, and on a flip-over out of acro:
  in angle, a drone that fell on its side pushes to level itself until the pilot cuts. TBD: before
  the first flight of a real drone; blocked by what sees a crash.
- Two conditions of the [arming](../../specs/scenarios/arming.md#what-the-drone-does). TBD: the
  battery above its warning threshold; blocked by that threshold, a
  [debt of power](power.md#debt). No error that forbids flight; blocked by the system errors of
  [diag](diag.md).
- The emergency stop. The arm switch cuts in the same code that arms: a failure of one is a
  failure of the other. TBD: a cut whatever `flight` does; blocked by `estop`.
- Disarming by itself: 10 s after an [arming](../../specs/scenarios/arming.md#what-ends-the-phase)
  with no take-off, 2 s after a [landing](../../specs/scenarios/flight.md#what-ends-the-phase).
  TBD; blocked by what sees the drone take off and land.
- `motor` tells nobody that it has cut: the inbox reads its count at each attitude told. TBD: a listener
  of `motor`; blocked by `estop`, which cuts there too.
- The limits and the curves are constants. TBD: tuned from the ground; blocked by `params`.

## Rules not followed

- [CPP-19](../../../rules/coding-rules/cpp.md#cpp-19-one-manager-per-component): `FlightInbox` is a
  second public class, which the program makes. `attitude` is given its listener as it is made,
  before `FlightManager` can be, which needs `attitude`.

## Risks

- **While the thread of `flight` is stuck, neither the arm switch nor a lost radio cuts.** The sticks
  still steer, and once the radio is lost, the last setpoint holds. After some events more, the queue
  is full, and [the refused post](#the-active-object) stops the processor: the motors then stop by
  [the ESC itself](esc.md#the-hold). TBD: a cut whatever `flight` does; blocked by `estop`, before
  the first flight ([debt](#debt)).
- **While the loop of `attitude` is stuck, the drone stays armed.** `esc` has stopped the motors
  after [the hold](esc.md#the-hold), but `motor` cuts them only at the next `apply()`: until the
  loop is back, or the pilot disarms, `flight` sees no cut, and `armed` stays at 1.
- **A cut, then a release, within one turn of the loop** of `attitude` is not seen: the motors
  do not stop, and the control keeps the integral of the flight before. The switch off, then on, are
  two frames, and a turn is shorter than the time between them
  ([attitude](attitude.md#the-loop), [rc](rc.md#the-frames)), so the case needs a silent IMU, or two
  switches that waited together, the thread of `rc` or of `flight` late. A [paused](sim.md#the-step)
  Gazebo makes it too: the frames go on, and the loop makes no turn.
- **A radio that comes back in range may arm with no gesture.** As a radio starts, the receiver
  first gives frames of its own, the sticks at the center, the throttle at 0.5 and the two
  switches off, before the true ones. The radio used asks for its arm switch off as it starts, so
  these frames arm nothing. The receiver unplugged, then plugged back, gives none: its first
  frame is a true one, and nothing arms, the arm switch on
  ([bench](../../process/tests.md#manual-tests)). Out of range, then back, was not tried: with
  such frames, `flight` would read off, then on, and arm with nobody moving the switch, against
  the [arming](../../specs/scenarios/arming.md#what-the-pilot-does). TBD: what the receiver gives
  then; blocked by a try, before the first flight.
- **A gesture arms late when `flight` is late**: the switch on waits in the queue, and the drone arms
  once it is taken. What came after it waits behind, and is taken next: if the attitude was lost
  meanwhile, the drone arms, then disarms at once, and ends disarmed.
- **A throttle that shakes around its limit posts an event a frame**, in flight too. `flight` takes
  them as they come: they fill the queue only if its thread is late by more frames than a burst.
- **One frame is enough**, to arm as to cut. A wrong frame that passes the
  [checksum](rc.md#risks) may flip the switch once: in flight, it cuts, and the drone falls; on
  the ground with the switch off, it arms until the next frame.
- **The tilt is the one that `attitude` estimates**: a drone
  [powered on in the hand](attitude.md#risks) may be refused while level, or arm while tilted.
