# Spike: lockstep between Gazebo and the simulated drones <!-- omit from toc -->

Read by: whoever specifies or builds the lockstep of the simulation platform.
Changed: never; a record of the evening of 2026-11-30. The spec that comes
out of it lives in the docs, not here.

## Table of contents <!-- omit from toc -->

- [Why this spike](#why-this-spike)
- [Impact on the time component](#impact-on-the-time-component)
- [What Gazebo does](#what-gazebo-does)
- [The problem without lockstep](#the-problem-without-lockstep)
- [Decided by the owner](#decided-by-the-owner)
- [The prototype](#the-prototype)
- [Measurements of the prototype](#measurements-of-the-prototype)
- [Guidance for the real thing](#guidance-for-the-real-thing)
- [Open questions](#open-questions)

## Why this spike

While testing the `time` component (branch `feat/time`) on Gazebo, a 1 kHz
`Timer` on the logical clock was seen to skip periods. This folder keeps
what was measured, decided and prototyped, so that a lockstep can be
specified later without doing it again.

## Impact on the time component

None. `ClockService`, `Timer`, `Timeout` and `AbsClockDriver` stay as they
are, and so does the rule that a callback only posts. In every test, `time`
followed its contract: stood still while paused, made exactly N calls for
`step N`, skipped the deadlines already past and counted them in
`missedPeriods()`. Everything below concerns `sim`, and later `imu` and
the control loop.

## What Gazebo does

Measured with gz-sim 10.7 (`gz sim --versions` 10.7.0), world `shapes.sdf`,
headless:

| Step   | RTF | `/clock` running | `/clock` paused |
| ------ | --- | ---------------- | --------------- |
| 1 ms   | 1   | 980 msg/s        | 863 msg/s       |
| 4 ms   | 1   | 245 msg/s        | 833 msg/s       |
| 10 ms  | 1   | 98 msg/s         | 847 msg/s       |
| 1 ms   | 2   | 1917 msg/s       | 834 msg/s       |

- `/clock` comes once per physics step, each 1 step later in simulated time.
- Paused, Gazebo goes on publishing the same time, at about 850 msg/s
  whatever the step and the RTF.
- `set_physics` sets the step and the RTF together: setting one resets the
  other to what the request carries.
- `real_time_factor: 0` is ignored by gz-sim 10.7 (answered true, previous
  RTF kept). Use a large RTF, 100, for "as fast as possible": about 4 on
  the laptop of the test (16 cores) with this tiny world.
- Stalls of about 100 ms come with gz-transport activity: a node joining,
  service calls. A UDP run with no service call had none (largest gap 3.2
  ms).

## The problem without lockstep

Today `SimManager` reads `/clock` and the logical clock follows it one way;
Gazebo never waits. A call is made when a time received reaches its
deadline, so:

| Case                                 | 1 kHz logical `Timer`                   |
| ------------------------------------ | --------------------------------------- |
| RTF 1, step 1 ms                     | 1000 calls/s, 0 missed after start-up   |
| Start-up, catch-up bursts at RTF 1   | 12 to 136 missed                        |
| Accelerated (RTF 2 to 4)             | 2 to 142 missed/s, 5 to 8 %             |
| Step 4 ms                            | 250 calls/s, 750 missed/s               |

The calls cannot come faster than the steps, and the steps that arrive
together give one call. A control loop driven this way does not see every
simulated step, and the physics runs ahead of it when the laptop cannot
keep up.

## Decided by the owner

On 2026-11-30, no ADR yet:

- The IMU is the GY-86 (MPU-6050, I2C) of `docs/hardware/hardware.md`, not
  the MPU-6000 on SPI3 of the board schematic. The `sensor_board` connector
  has no data-ready line.
- The IMU is read by I2C DMA, triggered by a timer. Target 1 kHz; 500 Hz is
  acceptable if 1 kHz does not fit (about 0.4 ms of bus per read at 400
  kHz).
- The fast loop (read, estimation, control, motor command) is not a
  `Timer`: it handles the event "sample k at time t_k is available", in one
  high-priority thread, and takes its dt from the sample timestamps.
- In simulation, Gazebo gives the sample of each step; the motor command of
  step k is the answer of the drone, and Gazebo waits for it (lockstep).
- One frame per direction and per step (see below).
- The step of Gazebo is checked at start-up against the sample period of
  the IMU; a mismatch fails the start.
- A reset of the world stops the `flight-controller`, dryly and documented.
- The drone identifier comes later; the concept is in
  `docs/architecture/concepts.md`, not specified yet.

## The prototype

In [`prototype/`](prototype), copied from a local sandbox of `feat/time`.
Reference only: not built from this branch, it needs the `time` and `sim`
libraries of `feat/time`, and it does not follow the coding rules.

- `lockstep/lockstep_system.cpp`: a Gazebo system plugin. PostUpdate sends
  `[seq, sim time, step]` once the physics step is done; the next
  PreUpdate blocks until every joined drone acked `seq`, at most a timeout
  (1 s). A drone joins with its first ack, from the next step on; a drone
  past the timeout is dropped and the world runs on. Over gz-transport
  topics, or UDP on localhost (`<udp_port>`), read with `ppoll` inside
  PreUpdate.
- `lockstep/shapes_lockstep*.sdf`: `shapes.sdf` with the plugin. A plugin
  in a world turns off the default systems: Physics, UserCommands and
  SceneBroadcaster are listed again.
- `lockstep_driver.{hpp,cpp}`: a variant of `GazeboClockDriver` that takes
  its time from the step messages and acks a step once every call due is
  made (a fake ack: the real one is the motor command).
- `main.cpp`: the test program: a 1 kHz logical `Timer` counting calls, a
  logical `Timeout`, a report each real second. `LOCKSTEP=1` or
  `LOCKSTEP=udp:14600` selects the lockstep driver.
- `gzctl.sh`: pause, play, step, RTF, step size, reset, via `gz service`.
- `lockstep/run.sh`: one measurement run, with a unique `GZ_PARTITION`.

## Measurements of the prototype

The "drones" are processes of the test program: no model in Gazebo, no
physics, no sensor, no computation. This is the cost of the protocol only.

| Case                              | `/clock` (today) | Lockstep, gz-transport | Lockstep, UDP |
| --------------------------------- | ---------------- | ---------------------- | ------------- |
| Missed periods, all cases         | up to 142/s      | 0                      | 0             |
| Max RTF, 1 drone                  | 4.1 to 4.5       | 2.0 to 2.9             | 3.0 to 3.9    |
| Wait of the plugin per step, mean | -                | 100 to 250 µs          | 6 to 50 µs    |
| Step received to ack, in drone    | -                | 5 to 55 µs             | 9 to 19 µs    |
| `step 10`, `step 1`, `step 7`     | -                | 10, 1, 7 calls         | same          |
| Drone killed                      | -                | 1 s stall, then runs   | same          |
| Drone restarted                   | -                | joins, 0 missed        | same          |

Scaling over UDP, RTF 100 asked, every drone joined for the whole run:

| Drones  | 0    | 1    | 5    | 10   | 20   | 30   |
| ------- | ---- | ---- | ---- | ---- | ---- | ---- |
| Max RTF | 3.72 | 2.70 | 1.75 | 1.67 | 1.68 | 1.73 |
| Missed  | -    | 0    | 0    | 0    | 0    | 0    |

The drones answer in parallel: the wait per step stays near 150 µs from 5
to 30 drones; only the sending grows, about 3 µs per drone.

## Guidance for the real thing

- **Frames.** Time, samples, motor command and ack are distinct contents,
  but each step needs them complete and in order: the drone needs t_k and
  every sample of step k before it runs, Gazebo needs command k before it
  steps. Two topics have no order between them. So one frame per
  direction and per step:

  | Direction      | Frame     | Content                                                                    |
  | -------------- | --------- | -------------------------------------------------------------------------- |
  | Gazebo → drone | Step k    | seq, t_k, step; IMU; barometer, compass, GPS only when they have a new one |
  | drone → Gazebo | Command k | seq, motor commands; receiving it is the ack                               |

  `sim` splits the step frame into separate events (one for `imu`, one for
  the barometer...), so above `sim` the code sees what it sees on the board.
- **Transport.** A direct socket (UDP or Unix) for the two frames, read in
  the Gazebo thread; gz-transport for the rest: world control, GUI, the
  exact state read by the backend. Shared memory if more RTF is needed.
- **Hooks.** Send in PostUpdate, wait in the next PreUpdate, apply the
  command there: the physics of step k+1 uses the command computed for t_k.
- **Joining.** An explicit handshake with the drone identifier, not an
  address or a PID; a drone that stops receiving steps registers again.
  The timeout is a parameter.
- **Reset.** The plugin is told of a reset by gz-sim and sends a reset
  frame; failing that, the drone sees the seq or the time go back. `sim`
  logs it and reports a failure to the main thread, which returns
  `EXIT_FAILURE`: the destructors run and the logs are flushed. Not
  `std::exit` from the driver thread, not `abort`.
- **Step check.** The first step frame carries the step; `sim::init()`
  fails if it does not match the sample period of the IMU. Slower logical
  timers need no check: their deadlines round up to a step.
- **Start-up.** The drone joins once `time` runs, not before.

## Open questions

- 50 drones (QG-4): the bound will be the physics of Gazebo, mostly on one
  core, with 50 multirotor models, motors and sensors, and the control of
  each drone once they outnumber the cores. Measure it with a real drone
  model.
- Within one step, whether the logical timers due at t_k fire before or
  after the control step.
- Lockstep bounds the slower logical timers to one step but does not make
  them deterministic; a bit-exact replay would need every component to
  report each step.
- Trigger of the I2C DMA: a hardware timer, or a `Timer` of `time` whose
  callback starts the transfer (more than posting). Decided with `imu`.
