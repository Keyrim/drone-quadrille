# sim <!-- omit from toc -->

Read by: anyone who works on the simulation platform, or on what the
flight controller exchanges with Gazebo.
Changed: when the realisation of `sim` changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
- [Time](#time)
- [The step](#the-step)
- [The simulated sensors](#the-simulated-sensors)
- [The simulated ESC](#the-simulated-esc)
- [The sticks](#the-sticks)
- [The exact state](#the-exact-state)
- [The link with Gazebo](#the-link-with-gazebo)
  - [Joining and leaving](#joining-and-leaving)
  - [What the lockstep costs](#what-the-lockstep-costs)
- [The drone and the world](#the-drone-and-the-world)
  - [The other worlds](#the-other-worlds)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)

## Code

[`cpp/lib/sim`](../../../cpp/lib/sim). It has two ends, joined by
[a link](#the-link-with-gazebo): `SimManager` and its backends, in the program of
a drone, and a plugin of Gazebo, in [`src/gazebo/`](../../../cpp/lib/sim/src/gazebo),
which the model of the drone names. The plugins of the window of Gazebo are in
[`src/window/`](../../../cpp/lib/sim/src/window). The files that Gazebo loads are in
`gazebo/`; [setup](../../process/setup.md#simulation) says how to start it.

## Time

The logical clock of a simulated drone is the simulated time of Gazebo:
`SimManager` moves its `act::timer::ManualTimerManager` to the time that each
step sends it: `logicalTimers()` is the logical clock of the drone, the manager
of the timers of the components. One simulation runs several flights, so a drone
finds the time of Gazebo far from zero: `SimManager::init()` returns once Gazebo
has welcomed the drone with its time, so nothing is armed on the logical clock
before it is known.

Gazebo waits for the drone at [each step](#the-step), so the time of the drone
never falls behind that of the physics. Paused, Gazebo sends no step: the time
stands still, and no timer is called.

The welcome sets the time of the timers; each step moves it by the difference,
with one call per deadline in the way, at its time. A time that is not later
calls no timer.

A reset of the world in Gazebo starts its time again from zero, and the logical
clock never goes back: the reset ends the link, and the program of each
simulated drone ends. A new one joins the world that was reset.

## The step

Gazebo waits, at each step of its physics, for the answer of the drone to the
step before: a lockstep
([ADR-0008](../../decisions/0008-gazebo-waits-for-the-drone.md)). The rotor
speeds calculated from the sensors of step k are those that the physics of step
k+1 uses.

```text
Gazebo, plugin of the drone                  program of the drone
PostUpdate k   physics k done
               sensors and exact state
               read, frame k          ──►    logical clock moved to t_k
                                             field, pressure, sample given
                                             exact state published
                                             queues emptied: rc, flight, imu, baro,
                                             attitude
PreUpdate k+1  waits for answer k     ◄──    answer k: rotor speeds, or none
               speeds applied
Update k+1     physics k+1
```

The frame leaves after the physics, so the drone calculates while Gazebo ends
its step.

In simulation, one thread runs the components that the time of the flight
paces, in the same order at each run
([ADR-0007](../../decisions/0007-the-control-loop-in-a-thread-of-its-own.md)):
a thread of `SimManager`, which receives the frames. It does all of the work of
a frame before it takes the next one:

1. The logical clock moves to the time of the frame: the timers that are due
   post in the queues.
2. The measures of the frame are given to their
   [simulated sensors](#the-simulated-sensors), the sample of the IMU last: its
   read takes the field.
3. The exact state of the frame is [published](#the-exact-state), when the program has a
   telemetry.
4. The queues are emptied, in the order that the program gave them, and again
   until none has a message.
5. The answer leaves, with [the speeds of the rotors](#the-simulated-esc) when
   there are some, and [the sticks](#the-sticks).

So a drone that is slow makes Gazebo slow, and loses no sample, up to
[the limit of an answer](#joining-and-leaving).

A queue is a `StepActiveObject`
([step_active_object.hpp](../../../cpp/lib/sim/include/sim/services/step_active_object.hpp)),
which the program gives to a manager in place of an `act::ao::ActiveObject`: the
manager sees no difference. A post from another thread, that of a timer of the
system clock, waits for the next step. `flight-controller-sim` runs [rc](rc.md),
[flight](flight.md), [imu](imu.md), [baro](baro.md) and [attitude](attitude.md) in the
steps, their queues emptied in that order: the sticks and the switches before the measures
that they control, `flight` just after `rc`, which posts to it.

While no frame comes, as when Gazebo is paused, the queues are still emptied, every
20 ms: `rc` goes on taking the radio, so an armed drone stays armed through a pause of
any length, and the arm switch or a lost radio still disarms it meanwhile. A step that
lasts longer than the timeout of the radio, up to
[the limit of an answer](#joining-and-leaving), does not disarm either, unless the radio
is gone: `rc` takes a frame before it looks at [its timer](rc.md#the-beat).

The program makes its managers once `init()` returned, then calls `startSteps()`:
until then, the time moves on, no measure is given, and each frame is answered.
When it stops, it calls `stop()` before it stops its components, once the thread of its
telemetry has [ended](#the-exact-state): `stop()` returns once a step that runs is
done, then ends the link, and no step runs after it, while the components stop and are
destroyed. The system clock goes on: the program then ends
[the beat of the radio](rc.md#the-usb-radio), which calls `rc`, before it destroys `rc`.

## The simulated sensors

The plugin of the drone makes its sensors from the model, their noise included,
and sends their measures in the frame of the step:

- the IMU and the compass with the classes of gz-sensors;
- the barometer by its own calculation, the standard atmosphere and the noise of
  the model: `AirPressureSensor`, the barometer of Gazebo, publishes its pressure
  and gives no way to read it.

The IMU gives a sample at each step, the compass and the barometer at the rate
of their model. Each still publishes what it gives the drone, on its topic of
Gazebo, for whoever looks: `sim` reads no topic. When the IMU of Gazebo fails,
no frame leaves for that step, and the program counts a missing sample:
`missingSamples()` counts the samples of the IMU missing in their times. A model
without one of the three sensors, or with one that Gazebo refuses, lets no
program join.

`sim` gives the backends of [imu](imu.md#variants) and of [baro](baro.md#variants),
`imuBackend()` and `baroBackend()`. Each step of a backend ends within its own call.

| Sensor        | How it is read                                                                                                                                                    |
| ------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| The IMU       | The sample of a frame is the data ready, and the read gives its values.                                                                                           |
| The compass   | A read of the IMU is a turn of the compass when a field came since the last one.                                                                                  |
| The barometer | [baro](baro.md) reads on its own timer, and gets the last pressure; no temperature. Before the first one, the read ends in `NO_DATA`, as the BMP581 just started. |

The program names its drone in `SimConfig`
([sim_config.hpp](../../../cpp/lib/sim/include/sim/models/sim_config.hpp)):
`flight-controller-sim` names the drone `quad`.

TBD: the simulated failures of the sensors; blocked by the scenarios of the
simulation, not designed yet.

## The simulated ESC

`escBackend()` is the backend of [esc](esc.md#variants). It keeps each command as
speeds of the rotors, for the answer of the step: the output n turns the rotor
n − 1, at the command times the highest speed of a rotor, which the program gives
in `SimConfig`
([gazebo_model.hpp](../../../cpp/lib/sim/include/sim/constants/gazebo_model.hpp)
has that of the drone below). The plugin turns the rotors before the physics of
the next step. An answer without speeds leaves the motors as they are. A command
given while no frame comes leaves with the next answer.

Gazebo keeps the last speeds for ever. So the four rotors are stopped:

- at the end of [the hold](esc.md#the-hold), a timer of the logical clock: the
  answer carries four stops. It stands still while Gazebo is paused;
- by the plugin, when a program that gave speeds leaves, however it leaves.

## The sticks

What the pilot does, and whether the radio is there, is seen next to the drone that it
flies. The sticks go to Gazebo by the link that is there already, so that they are those
that the drone flew the step with: `StickRelay`
([stick_relay.hpp](../../../cpp/app/flight-controller/sim/stick_relay.hpp)), of the
program, listens to [rc](rc.md#what-it-gives) and gives them to `setSticks()`, and each
answer carries the last ones
([sticks.hpp](../../../cpp/lib/sim/include/sim/models/sticks.hpp)). Neither `sim` nor `rc`
knows the other.

The plugin publishes them for the window, on the topic `/<drone>/sticks`: 20 times a second
of real time, in a pause too, and at once when the state changes. The message is a
`gz.msgs.Joy`, its axes the roll, the pitch, the yaw and the throttle, as `rc` scales them.
Its header holds a state, under the key `state`, the first of these that is true:

| State       | When                                                              | Said by |
| ----------- | ----------------------------------------------------------------- | ------- |
| `no drone`  | No program has joined.                                            | Gazebo  |
| `paused`    | Gazebo is paused: the drone is asked nothing, its sticks are old. | Gazebo  |
| `no radio`  | No frame of the radio came since the program started.             | Drone   |
| `lost`      | The radio is lost.                                                | Drone   |
| `receiving` | The sticks are those of the last frame.                           | Drone   |

Only `receiving` has axes: old sticks are never taken for those of now.

## The exact state

The exact state
([exact_state.hpp](../../../cpp/lib/sim/include/sim/models/exact_state.hpp)) is what
Gazebo knows of the drone, with no noise: the orientation and the position of the link
that holds the IMU, the angular rate and the speed of the IMU, which the model of the drone
puts at the origin of that link, with its axes. The plugin reads it after the physics, with
the sensors, so it is at the same instant as the sample of the IMU in the frame. A model
whose IMU no link holds lets no program join.

`SimManager` publishes it in the [telemetry](telemetry.md) of the drone, to be compared
with what the drone estimates
([ADR-0010](../../decisions/0010-the-exact-state-through-the-simulated-drone.md)), one
sample of each group per step:

| Group          | Channels        | Unit    | Natural rate | Scale  | Offset |
| -------------- | --------------- | ------- | ------------ | ------ | ------ |
| `sim.angles`   | `roll`, `pitch` | `deg`   | 1000 Hz      | 0.01   | 0      |
| `sim.angles`   | `heading`       | `deg`   | 1000 Hz      | 0.01   | 180    |
| `sim.rate`     | `x`, `y`, `z`   | `rad/s` | 1000 Hz      | 0.0011 | 0      |
| `sim.position` | `x`, `y`, `z`   | `m`     | 1000 Hz      | 0.01   | 0      |
| `sim.velocity` | `x`, `y`, `z`   | `m/s`   | 1000 Hz      | 0.01   | 0      |

- The angles and the rate read as the groups of the same names of
  [attitude](attitude.md#the-telemetry), with the same axes and signs. The position and the
  speed are in the axes of the world: east, north, up.
- Their time is that of the step, so that of the sample of the IMU and of the estimate made
  from it: at one rate, the exact state and the estimate are on the same rows of the CSV
  file.

No component of the flight reads it: `SimManager` gives it to the telemetry only.

The program calls `startTelemetry()` once its components have made their groups, so that
the columns of `sim` come after theirs. Without that call, the steps are the same, and
nothing is published. `SimManager` is made before the telemetry and destroyed after it, so
its groups cannot live as long as it does: `stop()` removes them. The program ends the
thread of the telemetry before it calls `stop()`, as that thread reads the groups
[with no lock](telemetry.md#the-tree-and-its-paths). The steps that run meanwhile publish
to a queue that nothing packs any more.

## The link with Gazebo

The plugin and `SimManager` exchange messages by `quadrille-sim-link`, a library
on the standard library and the sockets only, so that neither end brings the
other its dependencies. Each message is a struct sent as its bytes, for one
machine and one compiler
([models](../../../cpp/lib/sim/include/sim/models)):

| Message       | Way             | What it says                                                               |
| ------------- | --------------- | -------------------------------------------------------------------------- |
| `StepHello`   | Drone to Gazebo | A program asks to join.                                                    |
| `StepWelcome` | Gazebo to drone | Whether it is welcome, the time and the length of a step.                  |
| `StepFrame`   | Gazebo to drone | A step, with its sensors and the exact state, or why the link ends.        |
| `StepAnswer`  | Drone to Gazebo | The frame it answers, the speeds of the rotors when there are, the sticks. |

A change of one of them raises the version of the protocol
([step_link.hpp](../../../cpp/lib/sim/include/sim/constants/step_link.hpp)). A
message of another size, or an answer to another frame, ends the link.

The messages go over a Unix socket
([ADR-0008](../../decisions/0008-gazebo-waits-for-the-drone.md)), behind
`AbsStepTransport`. Its name is `quadrille-sim/<GZ_PARTITION>/<drone>`, in the
abstract namespace: a crash leaves no file, and two Gazebo with two partitions do
not mix. When the plugin cannot listen, as another Gazebo has the name or the
partition makes it too long, it logs the reason as an error, and the world runs with
no program.

### Joining and leaving

| What happens                                               | Gazebo                                                | The program of the drone                    |
| ---------------------------------------------------------- | ----------------------------------------------------- | ------------------------------------------- |
| It starts, Gazebo running or paused                        | Welcomes it, then waits for it from the next step on. | Goes on.                                    |
| No Gazebo answers                                          | -                                                     | Looks for one for 5 s, then `init()` fails. |
| Another program has the drone                              | Answers that the place is taken.                      | `init()` fails.                             |
| The two have two versions of the protocol                  | Tells it.                                             | `init()` fails.                             |
| A step of the world is not 1 ms, one sample                | Sees it leave.                                        | Leaves, `init()` fails.                     |
| It stops or crashes                                        | Sees it at once, goes on.                             | -                                           |
| It gives no answer for 1 s of real time, whatever holds it | Tells it, ends the link, goes on.                     | Ends in failure, once it runs again.        |
| The world is reset                                         | Tells it, ends the link; a new program may join.      | Ends in failure.                            |
| Gazebo closes                                              | -                                                     | Ends in failure.                            |

`linkState()` says where the link is, and why it was not made or has ended;
`describe()` gives the sentence that the programs show. A program that does not
answer is dropped at the same limit whatever holds it: a slow step, an endless loop,
a SIGSTOP or a breakpoint.

Gazebo shows only its errors by default, such as a socket or a sensor refused. That a
program left or was too late is seen with `gz sim -v 3` only; the program itself says
why it ends.

### What the lockstep costs

Measured with `lockstep-sim-check` on 2026-12-24, on the laptop, on commit
`e31e0f3`, one Gazebo without its window and nothing else heavy running. Each
figure is an average of two runs, 8 s a phase. The wait is what the lockstep adds to
Gazebo: the time that it stays stopped at a step, before the physics, until the answer
is there, not a round trip. The camera is that of
[the onboard view](#the-drone-and-the-world), its images read by a program.

| World      | Drone | Real-time factor at 1 | Factor flat out | Mean wait at 1 | Mean wait flat out |
| ---------- | ----- | --------------------- | --------------- | -------------- | ------------------ |
| No camera  | None  | 1.000                 | 10.3            | -              | -                  |
| No camera  | One   | 1.000                 | 8.0             | 2.3 µs         | 6.8 µs             |
| The camera | None  | 1.000                 | 2.9             | -              | -                  |
| The camera | One   | 1.000                 | 2.5             | 4.1 µs         | 32 µs              |

At real time, the mean wait of each run is under 6 µs out of the 1000 of a step. Over
all the runs, 99 % of the waits of each stayed under 32 µs at real time and under 0.5 ms
flat out, and the longest wait was 2.9 ms. No sample was missing or written over.

## The drone and the world

The drone, `quad`, is one [model](../../../cpp/lib/sim/gazebo/quad/model.sdf): its body,
its motors and its sensors. Its motors turn at the speeds of
[the simulated ESC](#the-simulated-esc), and the speeds of its rotors are published.

It is a typical 5-inch. None of these figures is measured on the drone:

| Figure                                             | Value                                 | From                                                                                |
| -------------------------------------------------- | ------------------------------------- | ----------------------------------------------------------------------------------- |
| Mass, battery and rotors included                  | 0.70 kg                               | Typical, 6S                                                                         |
| Motors from the centre                             | 0.0795 m along X and along Y          | 225 mm from a motor to the opposite one                                             |
| Inertia of the whole drone, X, Y, Z                | 0.0018, 0.0022, 0.0036 kg·m²          | Estimated from the mass and the size                                                |
| Highest thrust of a motor                          | 12 N, 7 times the weight for the four | A 2207 motor at 6S, under its static thrust                                         |
| Highest speed of a rotor                           | 2800 rad/s                            | 1750 KV at 6S, loaded                                                               |
| `motorConstant`                                    | 1.531e-6                              | 12 / 2800²                                                                          |
| `momentConstant`                                   | 0.013 m                               | Estimated for a 5.1-inch propeller                                                  |
| Time constants, up and down                        | 0.020 and 0.030 s                     | Estimated                                                                           |
| `rotorDragCoefficient`, `rollingMomentCoefficient` | 8.06428e-5 and 1e-6                   | Those of the X3, the example quadcopter of Gazebo: about 24 m/s held at 45° of tilt |
| Body that touches the ground                       | 0.22 × 0.22 × 0.06 m                  | The size of the frame                                                               |

Hovering takes 14 % of the throttle. The rotors have a mass, taken from the one of the
body, so that the whole makes 0.70 kg.

The sensors are the IMU, a sample per step of the physics, the compass and the
barometer. Their noise and their bias are in the model, so the drone does not know
them, and the exact attitude is left out of the message of the IMU. Their topics hold
the name of the drone; that of the speeds of the rotors is fixed, for one drone.

The onboard view, for the pilot, is a camera at the front of the drone, on the topic
`/quad/fpv`: 1280 × 720 at 60 images a second, 115° across, tilted up by 25° as on an FPV
drone, which leans forward to fly. No part of the drone is in its view. Nothing in the
flight software reads it, and Gazebo draws it only while something listens to it.

The [world](../../../cpp/lib/sim/gazebo/flight.sdf) `flight` gives its magnetic field by
hand, so that the magnetic north is exactly its Y axis. Its models, in the
[same folder](../../../cpp/lib/sim/gazebo), are there to be seen from the drone:

- lines on the ground, one every 5 m, tell the speed and the height;
- five gates, open on 2.5 m, make a loop of about 100 m to the left, the first one 15 m in
  front of the drone;
- three posts, of 2, 4 and 8 m, tell the height too;
- three slopes, of 10, 20 and 30°, 4 m by 4 m, are to land on and to arm from. They are behind the
  drone, from 8 m on, and climb to the west. The last one is steeper than
  [the arming](flight.md#the-arming) allows.

All but the lines can be hit, and none is within 5 m of the start. They are simple
shapes, and the sky is a texture installed with Gazebo: nothing is downloaded for this world.

The window shows the onboard view, and in a column on its right the panel that pushes the
drone and the 3D view. Its first docked panel takes the width that the column leaves, and
the last one of the column the height that the others leave: their order in the world is
the layout. No panel sets the pose of the drone: the gyroscope does not see such a move.

`ChaseCamera` ([chase_camera.hpp](../../../cpp/lib/sim/src/window/chase_camera.hpp)) keeps
the camera of the 3D view behind the drone, as in a game.
[Where it goes](../../../cpp/lib/sim/src/window/chase_view.hpp):

- 1.5 m behind the drone and 0.6 m above, to see what is in front of it. It stays level,
  and has the drone in the middle: the drone is seen to tilt, not the world;
- it turns with the heading of the drone, in about 0.25 s. While the drone is on its back,
  it keeps the last heading, which a flip would turn half round;
- it takes about 0.1 s to follow a move, to show the drone gain speed. But the drone never
  gets more than 0.7 m from the point that the camera follows: so no speed leaves the camera
  behind, and after a reset of the world, it is there at the next image.

It does not know the ground, which is not at the same height everywhere in
[the other worlds](#the-other-worlds): a slope or a wall behind the drone hides it.

It moves just before an image, and only when Gazebo has moved the drone: between two poses,
it would make the drone shake in the image. The `CameraTracking` of gz-gui follows from too
far at speed, and takes long to come back after a reset. The world has neither it nor
`InteractiveViewControl`, by which the mouse moves the camera: only one can move it. So
the entries of the right click that move the camera, to follow for instance, do nothing.

Over the bottom of the onboard view, `SticksPanel`
([sticks_panel.hpp](../../../cpp/lib/sim/src/window/sticks_panel.hpp)) shows
[the sticks](#the-sticks) as two squares, those of a radio, with their numbers. In any
state but `receiving`, it shows no stick, and says why in large letters: in red when the
radio is lost. With no message for 1 s, as when Gazebo has stopped, it says that there is
no drone. A plugin of the window is a library of its own: gz-gui finds the QML of a plugin
by the name of its library. What it calculates or writes is apart from it, tested with no
window.

### The other worlds

[`gazebo_worlds.py`](../../../scripts/gazebo_worlds.py) holds the list of the worlds. `flight` is
the one of the repository, for the checks, the sequences and the CI. The others are larger places
to fly in for the pleasure of it, and are not in the repository: their models are downloaded the
first time, from `models.gazebosim.org`, where the maintainers of Gazebo keep those of the former
Gazebo. That server has no HTTPS, so the SHA-256 of each archive is in the list, and is checked.

Each world is made from `flight` at each start: the same window, the same plugins and the same
drone, with the models in the place of the ground and of the obstacles. The models are moved, not
the drone: it starts at the origin, on the ground, facing east, and Gazebo calls each world
`flight`. So what flies in one flies in the others, with nothing to tell it.

The models are written again on the way, as this Gazebo does not read all of what the former one
did:

- the materials of Ogre 1: the leaves of the trees take their texture, cut by its transparency;
- the textures of a relief, installed with the former Gazebo: two are made instead;
- the position of a relief: Gazebo draws it where the `pos` of the relief says, and lets it be hit
  where the model is. It draws it without the heading of the model, so the drone starts at the
  heading 0 of a relief.

`baylands` has no shadows: with them, the laptop does not hold the real time. Measured on 2026-12-27
without the window, the onboard view read by a program, it went at 0.75 times the real time at most
with them, and at 1.2 without. With the window, the flight of `flight-sim-check` went at 0.999 to
1.000 times the real time in each world.

## Rules not followed

- [CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected):
  in the program of a drone, `sim` logs nothing: `SimManager` is made before
  [diag](diag.md), as it gives the timers of the logical clock, whose time each
  log carries. Its failures are returned to the program. The plugin logs in the
  console of Gazebo.

## Risks

- A push of the mouse that spins the drone above about 50 rad/s, faster than the
  gyroscope measures, can make the physics diverge at a step of 1 ms: Gazebo then stops
  with an error of ODE, and its window stays. Close it, and start Gazebo again.
- The models of [the other worlds](#the-other-worlds) are on a server that nobody promises to keep:
  without it, a world that is not downloaded yet does not start.
- One thread hides the races between two components, which each have a thread on the
  board: [the tests of attitude](../../process/tests.md) look for one.
- A breakpoint that holds a program for more than 1 s ends its flight
  ([joining and leaving](#joining-and-leaving)): start the program again.
