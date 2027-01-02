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
[its active object](#the-active-object). What comes from the radio takes two paths:

```text
rc --+-- switches, link --> FlightInbox --> queue --> FlightManager --> release, cut --> motor
     |                          ^                          |
     |                          |                          | start in a mode, stop
     |                      attitude                       v
     +-- sticks --------------------------------------> PilotReference --> setpoint --> attitude
```

- **The switches and the state of the link are events**: each change counts, in order. They go
  through [a queue](#the-events), and everything is decided in the thread of the object, one event
  after the other.
- **The sticks are a signal**: only the last ones count. They go straight to `attitude`, in the
  thread of `rc`, by [a service of their own](#the-sticks), and wake nothing.

| State    | At each frame                                                                         | At an event                              |
| -------- | ------------------------------------------------------------------------------------- | ---------------------------------------- |
| Disarmed | Keeps [the sticks](#the-sticks).                                                      | Cuts the motors, or [arms](#the-arming). |
| Armed    | Gives `attitude` the setpoint of [the sticks](#the-sticks), in [the mode](#the-mode). | Changes nothing, or [cuts](#the-cuts).   |

`FlightInbox`
([flight_inbox.hpp](../../../cpp/lib/flight/include/flight/services/flight_inbox.hpp)), the listener
of `attitude`, is what [posts the events](#the-events). `flight` then reads the last attitude from
[attitude](attitude.md#the-setpoint-and-the-last-attitude), for its state and its tilt. It gives
`attitude` a setpoint, and calls `release()`, `cut()` and `isCut()` of
[motor](motor.md#the-motor-cut). `attitude` and `motor` allow these five calls from any thread, and
none waits for the loop of `attitude`.

In a program that flies, nothing else calls `release()`: what `flight` refuses does not turn.

`init()` cuts the motors, and returns `true`: nothing in it can fail. Before it, nothing arms.
The program makes the inbox once `motor` is started, and gives it to `attitude`, which needs its
listener first. It calls `init()` once `attitude` is started, then starts the object of `flight`,
then that of `rc`.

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

What is told and what arms are one check: the drone is told ready when the last frame, with the
arm switch on, would arm it. A switch left on after a cut or a refusal is a condition missing for
this reason: every other condition may hold, and nothing arms.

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
At each event, in this order, it takes [the loss](#the-events) that the inbox keeps, reads the last
attitude, once, gives both to [the table](#the-states), tells the inbox what is decided, then the
listener, and [publishes](#the-telemetry). The loss is taken before the attitude is read: one that
comes between the two is kept for the next event.

The object holds `FlightManager::QUEUE_CAPACITY` events, 9, the longest burst: a link lost then up
again, the switches of the 4 frames of a full [receive ring](rc.md#the-frames) and of 1 more that
came meanwhile, 1 wake-up, and the event being handled. It is enough while `flight` keeps up, a
burst handled before the next one. **A post refused is an assertion**: a loss of the radio dropped
in silence would leave the drone armed.

On the flight controller board, the object is an
`act::ao::ActiveObject<FlightEvent, FlightManager::QUEUE_CAPACITY>`, with a stack of 4 KB. Its
priority is that of `rc`, below the control loop.

### The events

`FlightInbox` compares what it is told with what it was told before, and posts what may change the
state of the flight. It decides nothing:

| Event      | From the thread of | Posted when                                                                                                                |
| ---------- | ------------------ | -------------------------------------------------------------------------------------------------------------------------- |
| Switches   | `rc`               | The arm switch changes or, while disarmed, the mode switch or the low throttle. The first frame of a link always posts it. |
| Link       | `rc`               | The state of the link changes.                                                                                             |
| Conditions | `attitude`         | The state of the attitude changes, the tilt crosses its limit, or the motors are not as `flight` decided.                  |

`Conditions` is a wake-up, one at most waiting: it says nothing of what changed, and `flight` reads
the attitude and the cut when it takes it. What it is posted for is looked at in the control loop, at
each attitude told: nothing there waits nor logs.

- **In flight, the arm switch alone is looked at**. The mode switch and the throttle change nothing
  then, and a throttle that shakes around its limit would fill the queue. An event has the three:
  those that moved in flight are posted by the first frame once the drone is disarmed.
- **The motors are compared with what `flight` decided**: cut while the drone is armed, or released
  while it is not. Compared with the turn before, a cut made in the very turn of the release would
  not be seen. It is asked again at each turn, until the two agree. The loop may look just before
  `flight` says what it did: the wake-up is then for nothing, and changes nothing.
- **A loss of the attitude is kept until `flight` takes it**. `attitude` turns the motors again by
  itself once it is `READY`: a loss over before `flight` looks, its thread late, still disarms.
- **The tilt is not calculated while the drone is armed**: it cuts nothing then.

### The arming

The drone arms on a **fresh gesture**: a frame with the arm switch on, just after one with it
off, with no change of the state of the link between the two. So a switch that is already on
must go off first, at the start as after a cut, a refusal or a loss of the radio. An off seen
before a loss does not count: the switch may have moved while no frame came.

As the frame that ends the gesture is taken, three conditions hold, looked at in this order:

| Condition                | Limit                              | Why                                                              |
| ------------------------ | ---------------------------------- | ---------------------------------------------------------------- |
| The attitude is `READY`  |                                    | With no angular rate, `attitude` cannot control the drone.       |
| The throttle is low      | The one of [rc](rc.md#the-scaling) | The drone must not jump as it arms.                              |
| The drone is about level | Under `ARMING_TILT_LIMIT`          | On its side or on its back, its propellers would hit the ground. |

The limit of the tilt is strict, and in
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

The events are [those of the queue](#the-events), the link being up, which is `RECEIVING`, or down,
any other state. For a state and an event, the first line whose condition holds is taken:

| From               | Event      | Condition            | What is done             | To                 |
| ------------------ | ---------- | -------------------- | ------------------------ | ------------------ |
| `SwitchNotSeenOff` | Switches   | Switch off           | Cut                      | `SwitchSeenOff`    |
| `SwitchNotSeenOff` | Switches   |                      | Cut                      | The same           |
| `SwitchNotSeenOff` | Conditions |                      | Cut                      | The same           |
| `SwitchNotSeenOff` | Link down  |                      | Cut                      | The same           |
| `SwitchSeenOff`    | Switches   | Switch off           | Cut                      | The same           |
| `SwitchSeenOff`    | Switches   | No condition missing | Setpoint, release, log   | `Armed`            |
| `SwitchSeenOff`    | Switches   |                      | Log what is missing, cut | `SwitchNotSeenOff` |
| `SwitchSeenOff`    | Conditions |                      | Cut                      | The same           |
| `SwitchSeenOff`    | Link up    |                      |                          | `SwitchNotSeenOff` |
| `SwitchSeenOff`    | Link down  |                      | Cut                      | `SwitchNotSeenOff` |
| `Armed`            | Switches   | Switch off           | Cut, log                 | `SwitchSeenOff`    |
| `Armed`            | Switches   | Motors cut elsewhere | Cut, log                 | `SwitchNotSeenOff` |
| `Armed`            | Switches   | Attitude not `READY` | Cut, log                 | `SwitchNotSeenOff` |
| `Armed`            | Conditions | Motors cut elsewhere | Cut, log                 | `SwitchNotSeenOff` |
| `Armed`            | Conditions | Attitude not `READY` | Cut, log                 | `SwitchNotSeenOff` |
| `Armed`            | Link down  |                      | Cut, log                 | `SwitchNotSeenOff` |

The attitude is not `READY` for the table when it was lost since the event before, even if it is
`READY` again. An event with no line changes nothing: a link up while armed, for instance. Each line
that leaves `Armed` stops [the sticks](#the-sticks) too, between the cut and the log. While the drone
is disarmed, the switches of a frame also give [the mode](#the-mode).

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

| What                         | Seen                                                                                                                              |
| ---------------------------- | --------------------------------------------------------------------------------------------------------------------------------- |
| The arm switch is off        | At the first frame that says so.                                                                                                  |
| The radio is not `RECEIVING` | When `rc` tells it, after its [loss timeout](rc.md#the-link-and-its-loss).                                                        |
| The motors are cut           | At the turn of the control loop that sees it. Something else cut them, as `motor` does [after a silence](motor.md#the-motor-cut). |
| The attitude is not `READY`  | At the turn of the control loop that loses it, which [stops the motors](attitude.md#the-loop) by itself.                          |

To disarm, `flight` cuts the motors first, then stops giving the sticks, then logs it: nothing
delays the cut.

The radio and the attitude make the
[motor cut](../../specs/scenarios/failsafe.md#prerequisite-lost) of acro and of angle. Neither the
tilt nor the throttle cuts: upside down with the throttle at 0 is a normal move of acro. In angle,
the tilt will ([debt](#debt)).

`flight` is the one that cuts when the pilot is lost: a setpoint holds in `attitude` until the
next one, however old it is.

While the drone is disarmed, `cut()` is called again at each event. It costs a write in memory and
logs nothing. A release that `flight` did not make is [an event](#the-events) too: it is cut at the
turn of the loop that sees it. An event never both cuts the motors and releases them
([risks](#risks)).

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
it makes its own, `flight`. It publishes at each frame, and at each change of the state of the
link, at its time, once it is taken: from the thread of `flight` when it posted
[an event](#the-events), else at once from that of `rc`, with the last state.

| Group          | Channels                             | Unit | Natural rate | Scale | Offset |
| -------------- | ------------------------------------ | ---- | ------------ | ----- | ------ |
| `flight.state` | `armed`, 1 when the drone is, else 0 | None | 143 Hz       | 1     | 0      |
| `flight.state` | `angle`, 1 in angle, 0 in acro       | None | 143 Hz       | 1     | 0      |

`angle` is the mode that flies while the drone is armed, and that of the switch at each frame while
it is not: the pilot sees it before arming.

The natural rate is that of the frames: the few changes of the link come on top of it. They are
published because a loss of the radio brings no frame: without them, `armed` would stay at 1 on
the ground while the motors are cut. Asked at less than 5 Hz, the group may still miss a loss: its
sample comes 200 ms after the last frame, and `telemetry` keeps one a period.

A wake-up publishes nothing: the next frame shows what it changed.

The samples may come out of the order of their times. A frame that posted an event waits for
`flight`, and those after it that post none are published before it, with the state before it. It
happens in two cases: `flight` is late by more than a frame; or `rc`, late, takes several frames in
one turn, up to 4 in a full [receive ring](rc.md#the-frames), and the first one changes something.
Sorted by time, `armed` may then read 1, 0, 0, 1 at an arming: up to 3 frames, in the second case,
that show a cut which was not made.

### The logs

As built, in
[flight_actions.cpp](../../../cpp/lib/flight/src/services/flight_actions.cpp), one line at each
change and none at each frame:

| What                                    | Logged                                                                                                    |
| --------------------------------------- | --------------------------------------------------------------------------------------------------------- |
| The drone arms                          | One info: `armed in acro` or `armed in angle`.                                                            |
| A fresh gesture is refused              | One warning: `not armed`, and the first condition missing; when it is the tilt, its value and its limit.  |
| The drone disarms                       | One info: `disarmed`, and why. An attitude lost is `lost`, even if it starts or is `READY` again by then. |
| The switch is on, with no fresh gesture | Nothing.                                                                                                  |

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
- The limits and the curves are constants. TBD: tuned from the ground; blocked by `params`.

## Rules not followed

- [CPP-19](../../../rules/coding-rules/cpp.md#cpp-19-one-manager-per-component): `FlightInbox` is a
  second public class, which the program makes. `attitude` is given its listener as it is made,
  before `FlightManager` can be, which needs `attitude`.

## Risks

- **While the thread of `flight` is stuck, neither the arm switch nor a lost radio cuts.** The sticks
  still steer, and once the radio is lost, the last setpoint holds. After some changes more, the queue
  is full, and [the refused post](#the-active-object) stops the processor: the motors then stop by
  [the ESC itself](esc.md#the-hold). TBD: a cut whatever `flight` does; blocked by `estop`, before
  the first flight ([debt](#debt)).
- **While the loop of `attitude` is stuck, the drone stays armed.** `esc` has stopped the motors
  after [the hold](esc.md#the-hold), but `motor` cuts them only at the next `apply()`: until the
  loop is back, or the pilot disarms, `flight` sees no cut, and `armed` stays at 1.
- **A cut, then a release, within one turn of the loop** of `attitude` is not seen: the motors
  do not stop, and the control keeps the integral of the flight before. A turn lasts 1 ms, and
  10 ms while the IMU is silent. The switch off, then on, are two frames, 7 ms apart at least, so
  the case needs a silent IMU, or two switches that waited together, the thread of `rc` or of
  `flight` late. A [paused](sim.md#the-step) Gazebo makes it too: the frames go on, and the loop
  makes no turn.
- **A radio that comes back in range may arm with no gesture.** As a radio starts, the receiver
  first gives frames of its own, the sticks at the center, the throttle at 0.5 and the two
  switches off, before the true ones. The radio used asks for its arm switch off as it starts, so
  these frames arm nothing. The receiver unplugged, then plugged back, gives none: its first
  frame is a true one, and nothing arms, the arm switch on
  ([bench](../../process/tests.md#manual-tests)). Out of range, then back, was not tried: with
  such frames, `flight` would read off, then on, and arm with nobody moving the switch, against
  the [arming](../../specs/scenarios/arming.md#what-the-pilot-does). TBD: what the receiver gives
  then; blocked by a try, before the first flight.
- **A gesture arms late when `flight` is late**: the switch on waits in the queue, and the conditions
  are looked at once it is taken. It arms even if the attitude was lost and came back meanwhile, which
  lasts 200 ms at least: the motors then turn on a gesture made before the loss.
- **One frame is enough**, to arm as to cut. A wrong frame that passes the
  [checksum](rc.md#risks) may flip the switch once: in flight, it cuts, and the drone falls; on
  the ground with the switch off, it arms until the next frame.
- **The tilt is the one that `attitude` estimates**: a drone
  [powered on in the hand](attitude.md#risks) may be refused while level, or arm while tilted.
