# Logical components <!-- omit from toc -->

Read by: any architecture work, and anyone who adds or moves a
responsibility.
Changed: when a component is added, removed or changes responsibility,
after the owner's approval.

## Table of contents <!-- omit from toc -->

- [Diagram](#diagram)
- [Components](#components)

## Diagram

The components are drawn by level, the highest at the top: what the pilot
sees and does, what decides, what estimates, controls and cuts, what
reads and drives the hardware. Rounded boxes are the outside elements of
[context](../specs/context.md#outside-elements). An arrow says what a
component passes to another: the measurements go up, the commands go down.

```mermaid
block-beta
    columns 7
    space:4 BROWSER(["Browser"]) space:2
    space:7
    space:2 recorder space ui space fleet
    space:7
    space plan space flight space hmi space
    space:7
    space attitude space:4 estop
    space:7
    imu baro gps motor power space rc
    space:7
    space:3 esc space led space
    space:7
    IMU(["IMU, compass"]) BARO(["Barometer"]) GPS(["GPS"]) ESC(["ESC"])
    space LED(["LED"]) RX(["RC receiver,<br/>FPV radio<br/>or gamepad"])

    BROWSER <--> ui
    recorder -- "recorded flight" --> ui
    fleet -- "drones heard" --> ui
    ui -- "flight plan" --> plan
    ui -- "stop button" --> estop
    plan -- "setpoint" --> flight
    estop -- "stop" --> flight
    flight <--> attitude
    imu --> attitude
    baro -- "measurements" --> attitude
    gps --> attitude
    rc -- "pilot commands, mode" --> flight
    rc -- "arm switch" --> estop
    power -- "battery" --> flight
    attitude -- "motor thrusts" --> motor
    flight -- "release, cut" --> motor
    flight -- "state" --> hmi
    hmi -- "sequence" --> led
    led --> LED
    estop -- "motor cut" --> motor
    motor --> esc
    esc -- "battery voltage" --> power
    IMU --> imu
    BARO --> baro
    GPS --> gps
    RX --> rc
    esc <--> ESC
```

Arrows with no label: `imu` and `gps` pass measurements, as `baro` does,
`motor` passes the motor commands to `esc`, and `flight` passes the
setpoint down to `attitude`, which passes the state of the drone up to it.

The components below serve the others, and their arrows to them are not
drawn. `telemetry` and `diag` take from every component of the drone and
pass to `recorder` and `ui`. What goes between the drone and the ground is
carried by `datalink`. On the simulation platform, `sim` takes the place of
the hardware under `imu`, `baro`, `gps` and `esc`, and passes the exact state
of the drone to `recorder` through `telemetry`
([ADR-0010](../decisions/0010-the-exact-state-through-the-simulated-drone.md));
`rc` reads the FPV radio, or a gamepad, itself, plugged into the laptop, in
place of the RC receiver
([ADR-0009](../decisions/0009-the-radio-read-by-the-simulated-drone.md)).

```mermaid
block-beta
    columns 6
    time params diag telemetry datalink sim
    space:3 wifi space:2
    space:6
    space:3 WIFI(["Wi-Fi network"]) space GZ(["Gazebo"])

    datalink <--> WIFI
    wifi <--> WIFI
    sim <--> GZ
```

## Components

| Component   | Responsibility                                                                                                                                                                |
| ----------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `imu`       | Angular rates, accelerations and magnetic field, from the IMU and the compass, calibrated, in the axes of the drone.                                                          |
| `baro`      | Pressure, from the barometer.                                                                                                                                                 |
| `gps`       | Position and velocity, from the GPS.                                                                                                                                          |
| `rc`        | The pilot commands and the switches of the radio, whatever the path of the radio link.                                                                                        |
| `motor`     | The motors: the thrust wanted of each, by its place on the drone, turned into a motor command, and the motor cut.                                                             |
| `power`     | The power of the drone, the battery voltage first; read from the ESC today, from something else later.                                                                        |
| `esc`       | The ESC: the motor commands sent to it, and what it reports.                                                                                                                  |
| `attitude`  | The state of the drone, from the measurements, and the thrust of each motor, from a setpoint and that state, under the motor cap.                                             |
| `flight`    | Arming, the motor cut that ends it, and the setpoint of acro or angle, from the pilot commands. The other modes and fallback modes are its [debt](components/flight.md#debt). |
| `hmi`       | What the drone shows by itself, with no ground: its state, on its LED.                                                                                                        |
| `led`       | The LED: the sequences of flashes played on it.                                                                                                                               |
| `plan`      | The flight plan, turned into setpoints.                                                                                                                                       |
| `estop`     | The emergency stop: the motor cut ordered by the pilot, whatever `flight` does.                                                                                               |
| `telemetry` | What the drone measures, estimates and decides, sent to the ground live.                                                                                                      |
| `datalink`  | The data link: what the drone and the ground exchange, over the Wi-Fi network.                                                                                                |
| `wifi`      | The connection of a node to the Wi-Fi network: joined, kept, and its state told.                                                                                              |
| `time`      | The two clocks, as the timer managers the components read the time from and arm their countdowns and periodic calls on, and the display time.                                 |
| `params`    | The parameters: their values, their tuning, and their keeping from one power-up to the next.                                                                                  |
| `diag`      | The system errors and the logs.                                                                                                                                               |
| `fleet`     | The drones that are powered up, the version of their software, and whether each is still heard.                                                                               |
| `recorder`  | The recording of every flight on the ground, and its reading back.                                                                                                            |
| `ui`        | What the pilot sees and does on the web page.                                                                                                                                 |
| `sim`       | What exists on the simulation platform only: the hardware and the time played by Gazebo, and the exact state of the drone.                                                    |

The calibration of the IMU is computed on the laptop, by a script
([setup](../process/setup.md#calibrate-the-imu)), and applied by `imu`.

TBD: which component runs a calibration started from the ground; blocked by the
study of what each sensor needs.
