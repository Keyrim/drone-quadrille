# Context <!-- omit from toc -->

Read by: any spec work, any architecture work.
Changed: when the need or an imposed fact changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Intent](#intent)
- [Actors](#actors)
- [Goals](#goals)
- [Input documents](#input-documents)
- [Scope](#scope)
- [Outside elements](#outside-elements)
- [Quality goals](#quality-goals)
- [Constraints](#constraints)
- [Platforms and environments](#platforms-and-environments)

## Intent

Fly an existing 5-inch quad autonomously. Long-term horizon: synchronized
flight of several drones and a light show. Horizon of these specs: one
drone, from manual acro flight up to "take off, go there, land", with the
safety features that come with it.

## Actors

The pilot is the only actor. The pilot needs to:

- fly the drone with an FPV radio, or in simulation with a gamepad too, then
  let it follow a flight plan;
- stop the motors at any time;
- see the state of the drone, its telemetry and its errors live;
- tune the parameters from the ground;
- record every flight and read it back afterwards.

The ground is the laptop and its web page.

## Goals

- **G-1.** Good manual flight, first: acro, then angle, then angle +
  altitude hold, then position + altitude hold.
- **G-2.** Automatic flight: takeoff, go to a point, landing.
- **G-3.** Emergency stop ordered by the pilot, at any time.
- **G-4.** Automatic failsafe on failure: radio link loss, sensor, stuck
  software, crash.

The scenarios that detail them are in
[scenarios](scenarios/scenarios.md). The words of the domain are in the
[glossary](glossary.md).

## Input documents

None for the need: the owner states it in these specs.

The sources of the boards of the drone, with a description of their
schematics: the repository in `libs/drone-fc2-hw`, a submodule, at the
commit it is pinned to.

## Scope

In the system:

- the software of the drone, on its flight controller board and on its
  Wi-Fi module;
- the software of the ground, on the laptop, with its web page;
- on the simulation platform, what connects the flight software to Gazebo.

Out of the system:

- every piece of hardware, and Gazebo;
- the browser that shows the web page;
- the FPV video;
- the previous software of the drone.

Out for now, to be ignored in the design:

- Synchronized flight and light show. They drive only one of today's
  choices: the ground tools are multi-drone. Nothing else is prepared
  for them.
- RTK, sub-meter accuracy. GPS alone, accurate to a few meters, is enough
  for position hold and well-spaced synchronized flight.
- Phone app, VS Code extension. The web page opens in a phone browser if
  needed.
- Hardware kill switch.
- Geofence.
- Onboard logging. Nothing is stored on the drone: what it could not send
  before a reset or a battery cut can never be read back, and that is
  accepted.
- In-house 3D viewer, replay of a real flight in Gazebo.

## Outside elements

The system is the software, seen as a black box. Everything it talks to is
outside it, hardware included.

```mermaid
flowchart LR
    P([Pilot]) -->|sticks| R[FPV radio]
    P <-->|browser| SYS[system]
    R -->|USB joystick| SYS
    P -->|sticks, in simulation| J[Gamepad]
    J -->|USB| SYS
    R -->|RC link| RX[RC receiver]
    RX -->|UART| SYS
    SYS <-->|I2C| S[IMU, compass, barometer]
    SYS <-->|UART| GPS[GPS]
    SYS -->|DShot| ESC[ESC]
    ESC -->|telemetry| SYS
    SYS -->|pin| LED[LED]
    LED -->|flashes| P
    SYS <-->|Wi-Fi| N[Wi-Fi network]
    SYS <-->|Unix socket, gz-transport| G[Gazebo]
```

| Element       | Link                                                   | Contract                                                                                                                                                                                                                                                                                         |
| ------------- | ------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| FPV radio     | USB joystick, on the laptop                            | USB HID class                                                                                                                                                                                                                                                                                    |
| Gamepad       | USB, on the laptop, simulation platform only           | The input events of its driver, `xpad` of Linux                                                                                                                                                                                                                                                  |
| RC receiver   | UART, iBUS                                             | The decoders of Betaflight, [ibus.c](https://github.com/betaflight/betaflight/blob/master/src/main/rx/ibus.c), and of ArduPilot, [AP_RCProtocol_IBUS.cpp](https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_RCProtocol/AP_RCProtocol_IBUS.cpp): iBUS has no official specification |
| IMU           | I2C                                                    | Datasheet of the part                                                                                                                                                                                                                                                                            |
| Compass       | I2C                                                    | Datasheet of the part                                                                                                                                                                                                                                                                            |
| Barometer     | I2C                                                    | Datasheet of the part                                                                                                                                                                                                                                                                            |
| GPS           | UART                                                   | Interface description of the part                                                                                                                                                                                                                                                                |
| ESC           | DShot, and the telemetry line of the ESC               | The references below                                                                                                                                                                                                                                                                             |
| LED           | A pin of the flight controller board                   | The schematic of the board, in [hardware](../hardware/hardware.md#flight-controller-board)                                                                                                                                                                                                       |
| Wi-Fi network | Wi-Fi                                                  | None: it carries what the drone and the ground exchange, both in the system                                                                                                                                                                                                                      |
| Browser       | The web page                                           | Web standards                                                                                                                                                                                                                                                                                    |
| Gazebo        | Unix socket and gz-transport, simulation platform only | The messages of [the link of the simulated drone](../architecture/components/sim.md#the-link-with-gazebo) for the socket; the message definitions of Gazebo for gz-transport                                                                                                                     |

Neither DShot nor the telemetry line of the ESC has an official specification.
The contract of the ESC is that of these references:

- the code of Betaflight 4.3.0,
  [dshot.c](https://github.com/betaflight/betaflight/blob/4.3.0/src/main/drivers/dshot.c)
  and the `dshot` files next to it: the frame, its values, and the order and the
  rate of its bits;
- the code of ArduPilot,
  [RCOutput.h](https://github.com/ArduPilot/ardupilot/blob/Copter-4.5.7/libraries/AP_HAL/RCOutput.h):
  how long the line is high for a 0 and for a 1;
- the
  [manual](https://github.com/bitdump/BLHeli/blob/master/BLHeli_32%20ARM/BLHeli_32%20manual%20ARM%20Rev32.x.pdf)
  of BLHeli_32, the firmware of the ESC: how it arms, the lowest rate of the
  frames, and how long it waits for one;
- for the telemetry line, the code of Betaflight 4.3.0,
  [esc_sensor.c](https://github.com/betaflight/betaflight/blob/4.3.0/src/main/sensors/esc_sensor.c),
  and of ArduPilot,
  [AP_BLHeli.cpp](https://github.com/ArduPilot/ardupilot/blob/Copter-4.5.7/libraries/AP_BLHeli/AP_BLHeli.cpp):
  its baud rate, the bytes of an answer and their checksum.

## Quality goals

By priority: when two conflict, the higher one wins.

| Goal                            | Statement                                                                                                                           | Quality scenarios                                                                                                                                                                                                                                                                        |
| ------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **QG-1. Safety**                | The pilot can always stop the motors, and every failure leads to a known failsafe.                                                  | From the end of the pilot's gesture to the motor cut: under 100 ms, for each gesture of the emergency stop. Each trigger of [failsafe](scenarios/failsafe.md), provoked, leads to its failsafe.                                                                                          |
| **QG-2. Testability**           | The flight software runs on a PC in simulation, built from the same sources, the physics done by Gazebo, time possibly accelerated. | Every phase of the story plays in simulation with the flight software built from the sources of the drone, unchanged. With simulated time accelerated or paused, no timeout fires wrongly.                                                                                               |
| **QG-3. Observability**         | The pilot sees the state of the drone live, and every flight is recorded on the ground with its errors.                             | A drone is visible on the ground less than 2 s after it is powered up. After a loss of the data link of a few seconds, the recording of the flight has no gap. TBD: how many seconds; blocked by the memory left on the drone. An error raised then cleared stays visible on the ground. |
| **QG-4. Multi-drone readiness** | The ground tools handle several drones by design.                                                                                   | What the drones and the ground exchange holds with 50 drones at the same time, shown in simulation with 50 simulated drones.                                                                                                                                                             |

## Constraints

- One person is owner, developer and pilot.
- Gazebo does the physics and the 3D view in simulation.
- The pilot's interface on the laptop is a web page in a browser.
- The Wi-Fi network is shared: the drone joins it, and never creates its
  own.
- Standards, licences, deadline: none.
- Regulation: ignored.

## Platforms and environments

| Platform    | Where        | What differs from the product                                                                                                                                                                                                                                                                                                                                    |
| ----------- | ------------ | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Free flight | On the drone | Nothing: the product.                                                                                                                                                                                                                                                                                                                                            |
| Bench       | On the drone | Propellers removed.                                                                                                                                                                                                                                                                                                                                              |
| Simulation  | On a PC      | Gazebo replaces the hardware and the physics. The pilot flies a simulated drone with the radio or a gamepad plugged into the laptop; one with neither stays disarmed. Time can be accelerated or paused. The exact state of the simulated drone, known to Gazebo, is recorded with the flight. The simulated sensors are noisy and biased, as the real ones are. |

One radio flies one drone. On the drone, the radio is the one paired with its
receiver.

Environments: none. The system reaches no backend outside itself.
