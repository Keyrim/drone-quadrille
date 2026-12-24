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
- [The link with Gazebo](#the-link-with-gazebo)
  - [Joining and leaving](#joining-and-leaving)
  - [What the lockstep costs](#what-the-lockstep-costs)
- [The drone and the world](#the-drone-and-the-world)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)

## Code

[`cpp/lib/sim`](../../../cpp/lib/sim). It has two ends, joined by
[a link](#the-link-with-gazebo): `SimManager` and its backends, in the program of
a drone, and a plugin of Gazebo, in [`src/gazebo/`](../../../cpp/lib/sim/src/gazebo),
which the model of the drone names. The files that Gazebo loads are in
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
               sensors read, frame k  ──►    logical clock moved to t_k
                                             field, pressure, sample given
                                             queues emptied: imu, baro, attitude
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
3. The queues are emptied, in the order that the program gave them, and again
   until none has a message.
4. The answer leaves, with [the speeds of the rotors](#the-simulated-esc) when
   there are some.

So a drone that is slow makes Gazebo slow, and loses no sample, up to
[the limit of an answer](#joining-and-leaving).

A queue is a `StepActiveObject`
([step_active_object.hpp](../../../cpp/lib/sim/include/sim/services/step_active_object.hpp)),
which the program gives to a manager in place of an `act::ao::ActiveObject`: the
manager sees no difference. A post from another thread, that of a timer of the
system clock, waits for the next step. While no frame comes, as when Gazebo is
paused, the queues are still emptied, every 20 ms. `flight-controller-sim` runs
[imu](imu.md), [baro](baro.md) and [attitude](attitude.md) in the steps, their
queues emptied in that order.

The program makes its managers once `init()` returned, then calls `startSteps()`:
until then, the time moves on, no measure is given, and each frame is answered.
It calls `stop()` first when it stops: `stop()` returns once a step that runs is
done, then ends the link, and nothing is called after it, while the components
stop and are destroyed.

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
the next step. An answer without speeds leaves the motors as they are: a program
that sends no command leaves them to the autopilot. A command given while no
frame comes leaves with the next answer.

Gazebo keeps the last speeds for ever. So the four rotors are stopped:

- at the end of [the hold](esc.md#the-hold), a timer of the logical clock: the
  answer carries four stops. It stands still while Gazebo is paused;
- by the plugin, when a program that gave speeds leaves, however it leaves.

## The link with Gazebo

The plugin and `SimManager` exchange messages by `quadrille-sim-link`, a library
on the standard library and the sockets only, so that neither end brings the
other its dependencies. Each message is a struct sent as its bytes, for one
machine and one compiler
([models](../../../cpp/lib/sim/include/sim/models)):

| Message       | Way             | What it says                                                        |
| ------------- | --------------- | ------------------------------------------------------------------- |
| `StepHello`   | Drone to Gazebo | A program asks to join.                                             |
| `StepWelcome` | Gazebo to drone | Whether it is welcome, the time and the length of a step.           |
| `StepFrame`   | Gazebo to drone | A step, with the measures of its sensors, or why the link ends.     |
| `StepAnswer`  | Drone to Gazebo | The frame it answers, and the speeds of the rotors when there are.  |

A change of one of them raises the version of the protocol
([step_link.hpp](../../../cpp/lib/sim/include/sim/constants/step_link.hpp)). A
message of another size, or an answer to another frame, ends the link.

It goes over one of two transports, behind `AbsStepTransport`:

- a Unix socket, named `quadrille-sim/<GZ_PARTITION>/<drone>` in the abstract
  namespace: a crash leaves no file, and two Gazebo with two partitions do not
  mix;
- UDP on 127.0.0.1, at the port 14600.

The plugin listens on both; when one of the two is taken, the other serves
alone. The program picks one in `SimConfig`, the Unix socket by default. No
program offers UDP, except `lockstep-sim-check --udp`. TBD: which transport
stays; blocked by the owner's choice
([ADR-0008](../../decisions/0008-gazebo-waits-for-the-drone.md)).

### Joining and leaving

| What happens                                 | Gazebo                                                                       | The program of the drone                        |
| -------------------------------------------- | ---------------------------------------------------------------------------- | ----------------------------------------------- |
| It starts, Gazebo running or paused          | Welcomes it, then waits for it from the next step on.                        | Goes on.                                        |
| No Gazebo answers                            | -                                                                            | Looks for one for 5 s, then `init()` fails.     |
| Another program has the drone                | Answers that the place is taken.                                             | `init()` fails.                                 |
| The two have two versions of the protocol    | Tells it.                                                                    | `init()` fails.                                 |
| A step of the world is not 1 ms, one sample  | Sees it leave.                                                               | Leaves, `init()` fails.                         |
| It stops or crashes                          | Sees it at once, a crash over UDP at the next frame or limit; goes on.       | -                                               |
| It gives no answer for 1 s of real time      | Tells it, ends the link, goes on.                                            | Ends in failure.                                |
| The same, but a debugger holds it            | Waits with no limit, until the debugger lets it go or ends it.               | Goes on.                                        |
| The world is reset                           | Tells it, ends the link; a new program may join.                             | Ends in failure.                                |
| Gazebo closes                                | -                                                                            | Ends in failure.                                |

`linkState()` says where the link is, and why it was not made or has ended;
`describe()` gives the sentence that the programs show. A debugger is seen by
`TracerPid` in `/proc/<pid>/status`, read once the limit is reached. Gazebo shows
only its errors by default: that a port is taken, or that a program left or was
too late, is seen with `gz sim -v 3` only; the program itself says why it ends.

### What the lockstep costs

Measured with `lockstep-sim-check` on 2026-12-24, on the laptop, on commit
`214c386`, one Gazebo without its window and nothing else heavy running. Each
figure with a drone is an average: of three runs without the camera, of two with
it. The wait is what the lockstep adds to Gazebo: the time that it stays stopped
at a step, before the physics, until the answer is there, not a round trip. The
camera, 1280 x 720 at 60 images a second, its images read by a program, is not in
the world of this repository.

| World      | Drone     | Real-time factor at 1 | Factor flat out | Mean wait at 1 | Mean wait flat out |
| ---------- | --------- | --------------------- | --------------- | -------------- | ------------------ |
| No camera  | None      | -                     | 14              | -              | -                  |
| No camera  | Over Unix | 1.000                 | 11.2            | 1.8 µs         | 5.4 µs             |
| No camera  | Over UDP  | 1.000                 | 10.7            | 1.9 µs         | 5.7 µs             |
| The camera | None      | 1.000                 | 3.3             | -              | -                  |
| The camera | Over Unix | 1.000                 | 2.7             | 2.6 µs         | 38 µs              |
| The camera | Over UDP  | 1.000                 | 2.7             | 2.2 µs         | 24 µs              |

At real time, the wait is about 2 µs out of the 1000 of a step. Over all the
runs with a drone, 99 % of the waits of each stayed under 10 µs at real time and
under 0.5 ms flat out, and the longest wait was 2.3 ms. No sample was missing or
written over.

## The drone and the world

The autopilot of Gazebo hides the commands of the motors. So the drone, `quad`, exists
with it and without it, over one frame:

| Model                                                                                  | What it holds                                                                                                                        |
| -------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------ |
| [The frame](../../../cpp/lib/sim/gazebo/common/quad_frame/model.sdf)                   | The body, the motors, the sensors and the plugin of the drone.                                                                       |
| [With the autopilot](../../../cpp/lib/sim/gazebo/autopilot/quad/model.sdf), by default | The frame, and the autopilot, which flies it.                                                                                        |
| [Without it](../../../cpp/lib/sim/gazebo/own-motors/quad/model.sdf)                    | The frame, which turns its motors at the speeds of [the simulated ESC](#the-simulated-esc), and the speeds of its rotors, published. |

Both have the same name and the same sensors: the world is the same, and
[setup](../../process/setup.md#simulation) says how to start each.

The sensors are the IMU, a sample per step of the physics, the compass and the
barometer. Their noise and their bias are in the model, so the drone does not know
them, and the exact attitude is left out of the message of the IMU. Their topics hold
the name of the drone; those of the motors and of the autopilot are fixed, for one
drone.

Debt: the masses and the motors are those of the example quadcopter of Gazebo, the X3,
for which the autopilot is set. They give way to the figures of the 5-inch, and the
drone with the autopilot goes, when the control of the drone flies it.

The [world](../../../cpp/lib/sim/gazebo/flight.sdf) `flight` gives its magnetic field by
hand, so that the magnetic north is exactly its Y axis. Its window has no panel that
sets the pose of the drone: the gyroscope does not see such a move.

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
- One thread hides the races between two components, which each have a thread on the
  board: [the tests of attitude](../../process/tests.md) look for one.
- A program held by a debugger holds Gazebo
  ([joining and leaving](#joining-and-leaving)): end the program before Gazebo.
- Over UDP, a Gazebo killed between two steps is taken for a pause by the drone,
  whose program goes on: stop it by hand.
- Over UDP, a crash while Gazebo is paused keeps the place taken
  ([joining and leaving](#joining-and-leaving)): let Gazebo make a step before a
  new program joins.
- UDP has one port, whatever the partition: of two Gazebo, the first takes it, and
  a program over UDP joins that one, which may not be its own. Run one Gazebo to
  use UDP.
