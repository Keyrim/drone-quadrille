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
- [The drone and the world](#the-drone-and-the-world)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)

## Code

[`cpp/lib/sim`](../../../cpp/lib/sim). The files that Gazebo loads are in its
`gazebo/`; [setup](../../process/setup.md#simulation) says how to start it.

## Time

The logical clock of a simulated drone is the simulated time of Gazebo:
`SimManager` reads the topic `/clock` with gz-transport, and moves its
`act::timer::ManualTimerManager` to it: `logicalTimers()` is the logical
clock of the drone, the manager of the timers of the components.
Gazebo publishes it at each physics step, and goes on publishing the same
time while paused: paused, the time stands still and no call is made. One
simulation runs several flights, so a drone finds the time of Gazebo far
from zero: `SimManager::init()` returns once it has the first time of
Gazebo, and fails if none comes, so nothing is armed on the logical clock
before it is known.

The drone follows the clock of Gazebo, and Gazebo does not wait for it. TBD:
a lockstep, where Gazebo waits at each step for the motor commands of each
drone; blocked by the choice of how Gazebo waits.

The first time of Gazebo sets the time of the timers; a later one moves
it by the difference, with one call per deadline in the way, at its time,
in [the step](#the-step): a step longer than a period, or several steps
received at once, as when the simulation is accelerated, misses none. A
time that is not later calls no timer.

A reset of the world in Gazebo starts its time again from zero, and the
logical clock never goes back: a reset during a flight stops the
`flight-controller` of each simulated drone. TBD: how the reset is
detected; until then, the logical clock stands still after a reset, and no
measure is given, until the time of Gazebo passes the time it had.

## The step

In simulation, one thread runs the components that the time of the flight
paces, in the same order at each run
([ADR-0007](../../decisions/0007-the-control-loop-in-a-thread-of-its-own.md)):
that of gz-transport, which gives every message of Gazebo, one at a time.
`SimManager` does all of the work of a message before it takes the next one:

1. The logical clock moves to the time of the message, that of its step: the
   timers that are due post in the queues.
2. The measure, if the message has one, is given to its
   [simulated sensor](#the-simulated-sensors).
3. The queues are emptied, in the order that the program gave them, and again until
   none has a message.

So a stop of Gazebo, then hundreds of messages at once, loses no sample as long as the
buffers of gz-transport hold them: each is worked through before the next one is taken.

A queue is a `StepActiveObject`
([step_active_object.hpp](../../../cpp/lib/sim/include/sim/services/step_active_object.hpp)),
which the program gives to a manager in place of an `act::ao::ActiveObject`: the
manager sees no difference. A post from another thread, that of a timer of the
system clock, waits for the next step. `flight-controller-sim` runs [rc](rc.md),
[imu](imu.md), [baro](baro.md) and [attitude](attitude.md) in the steps, their queues
emptied in that order: the sticks before the measures that they control.
[flight](flight.md) has no queue: `rc` calls it, in the same steps.

While Gazebo is paused, each time it publishes still empties the queues: `rc` goes on
taking the radio, so an armed drone stays armed through a pause of any length, and the
arm switch or a lost radio still disarms it meanwhile. When Gazebo stalls instead, and
sends nothing, `rc` tells no loss at the return, however long it lasted, unless the radio
is gone: it takes a frame before it looks at [its timer](rc.md#the-beat).

The program makes its managers once `init()` returned, then calls `startSteps()`:
until then, the time moves on and no measure is given. It calls `stop()` first when it
stops: a mutex is held during a step, so `stop()` returns once the one that runs is
done, and no step runs after it, while the components stop and are destroyed. The system
clock goes on: the program then ends [the beat of the radio](rc.md#the-usb-radio), which
calls `rc`, before it destroys `rc`.

## The simulated sensors

`sim` gives the backends of [imu](imu.md#variants) and of [baro](baro.md#variants),
`imuBackend()` and `baroBackend()`. Each step of a backend ends within its own call.

| Sensor        | How it is read                                                                                                                                                    |
| ------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| The IMU       | Its message is the data ready, and the read gives its values.                                                                                                     |
| The compass   | A read of the IMU is a turn of the compass when a field came since the last one.                                                                                  |
| The barometer | [baro](baro.md) reads on its own timer, and gets the last pressure; no temperature. Before the first one, the read ends in `NO_DATA`, as the BMP581 just started. |

The program names the topics it wants in `SimConfig`
([sim_config.hpp](../../../cpp/lib/sim/include/sim/models/sim_config.hpp)), none by
default: `flight-controller-sim` names those of the drone `quad` in the world
`flight`. Two things that gz-transport does in silence are told:

- a topic that it never finds: `silentTopics()` names each sensor that gave nothing in
  the first second of simulated time. `flight-controller-sim` logs an error for each,
  then ends in failure;
- a message that it drops when the drone is too slow: `missingSamples()` counts the
  samples of the IMU missing in their times, but not those dropped after a reset.

TBD: the simulated failures of the sensors; blocked by the scenarios of the
simulation, not designed yet.

## The simulated ESC

`escBackend()` is the backend of [esc](esc.md#variants). It sends each command once, as
the speeds of the rotors of Gazebo: the output n turns the rotor n − 1, at the command
times the highest speed of a rotor. The program names the topic and that speed in
`SimConfig`, none by default; `simMotorsOf()`
([sim_motors_of.hpp](../../../cpp/lib/sim/include/sim/utilities/sim_motors_of.hpp))
gives those of the drone below.

Gazebo keeps the last speeds for ever. So the backend stops the four rotors:

- at the end of [the hold](esc.md#the-hold), a timer of the logical clock: it stands
  still while Gazebo is paused;
- in `stop()` of `SimManager`, if a command was ever sent.

A command is sent from [a step](#the-step) only.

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
the name of the drone; those of the motors are fixed, for one drone.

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
- three posts, of 2, 4 and 8 m, tell the height too.

The gates and the posts can be hit, and none is within 5 m of the start. They are simple
shapes, and the sky is a texture installed with Gazebo: nothing is downloaded.

The window shows the onboard view, and in a column on its right the panel that pushes the
drone and the 3D view. Its first docked panel takes the width that the column leaves, and
the last one of the column the height that the others leave: their order in the world is
the layout. The 3D view follows the drone because the world asks for it, on the topic
`/gui/track`: with gz-gui 10.2, the target set in the panel `CameraTracking` is read, but
not followed. No panel sets the pose of the drone: the gyroscope does not see such a move.

## Rules not followed

- [CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected):
  `sim` logs nothing: `SimManager` is made before [diag](diag.md), as it
  gives the timers of the logical clock, whose time each log carries. Its
  failures are returned to the program.

## Risks

- A program that crashes leaves the rotors of Gazebo turning. So does a `stop()` whose
  stops do not leave, and nothing tells it. Run `flight-controller-sim` again: it sends stops
  until it is armed, and the rotors stop about 0.2 s after its start.
- A push of the mouse that spins the drone above about 50 rad/s, faster than the
  gyroscope measures, can make the physics diverge at a step of 1 ms: Gazebo then stops
  with an error of ODE, and its window stays. Close it, and start Gazebo again.
- One thread hides the races between two components, which each have a thread on the
  board: [the tests of attitude](../../process/tests.md) look for one.
- With several Gazebo at once on the laptop, a topic may never be found: the sensor is
  told silent. Start again, with one.
- Without lockstep, a laptop that cannot keep up lets the physics run
  ahead of the control loop, and the flight in simulation differs from
  the flight on the drone.
- When a program stops while Gazebo publishes, a message already being handled may
  still run in `SimManager` after it is gone: gz-transport does not wait for it.
