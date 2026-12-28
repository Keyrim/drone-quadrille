# Containers <!-- omit from toc -->

Read by: anyone who adds, splits or moves a program of the system, or a
link between two of them, and anyone who builds or deploys one.
Changed: when a container, a variant, a node or a link is added, removed
or changed, after the owner's approval.

## Table of contents <!-- omit from toc -->

- [Terms](#terms)
- [Free flight and bench](#free-flight-and-bench)
- [Simulation](#simulation)
- [The containers](#the-containers)
- [Nodes](#nodes)
- [Links](#links)

## Terms

A **container** is a program that must run for the system to work: a
firmware, a process, a web page. It is not a Docker container. Each
container has its own entry point.

A **variant** is a build of a container that keeps its responsibilities
and swaps how some of them are done: on real hardware, or on Gazebo.
A container with different responsibilities is another container.

A **node** is what a container runs on: a board, an OS, a browser.

The test programs, and the tools that act on the system from outside
(flashing, scripts), are not containers.

## Free flight and bench

The product. The bench differs only by its propellers removed. Rounded
boxes are the [outside elements](../specs/context.md#outside-elements); a
label says what a link carries, then its transport.

```mermaid
flowchart LR
    subgraph fcb[Flight controller board]
        FC[flight-controller<br/>board]
    end
    subgraph wifi[Wi-Fi module]
        GW[gateway]
    end
    subgraph laptop[Laptop, devcontainer]
        BE[backend]
    end
    subgraph browser[Browser]
        WP[web page]
    end
    RX([RC receiver]) -->|"sticks [UART]"| FC
    SEN([IMU, compass, barometer]) <-->|"measurements [I2C]"| FC
    GPS([GPS]) <-->|"position [UART]"| FC
    FC <-->|"motor commands, telemetry [DShot]"| ESC([ESC])
    FC <-->|"drone data [UART]"| GW
    GW <-->|"drone data [UDP, Wi-Fi network]"| BE
    BE <-->|"page, actions [HTTP, WebSocket]"| WP
```

"Drone data" is everything the data link carries: state, telemetry,
parameters, flight plan, logs.

## Simulation

Everything runs on the laptop. Gazebo replaces the hardware and the
physics: the flight controller runs in its `sim` variant, one process per
simulated drone, and talks to the backend directly, with no gateway. It
takes the exact state of the drone from Gazebo with its sensors, and sends it
to the backend in the drone data, to be recorded with the flight: the backend
reads nothing from Gazebo
([ADR-0010](../decisions/0010-the-exact-state-through-the-simulated-drone.md)).

The flight controller reads the FPV radio, or a gamepad, itself, plugged into
the laptop: one radio flies one drone
([ADR-0009](../decisions/0009-the-radio-read-by-the-simulated-drone.md)). A
simulated drone may be flown by a [file of stick moves](../process/sequences.md)
instead.

The simulated time is the clock of Gazebo: [sim](components/sim.md#time)
says how each simulated drone follows it.

```mermaid
flowchart LR
    subgraph laptop[Laptop, devcontainer]
        FC[flight-controller<br/>sim, one per drone]
        BE[backend]
    end
    subgraph browser[Browser]
        WP[web page]
    end
    R([FPV radio or gamepad]) -->|"sticks [USB joystick]"| FC
    FC <-->|"time, sensors, exact state, motor commands [Unix socket]"| GZ([Gazebo])
    BE <-->|"drone data [UDP, localhost]"| FC
    BE <-->|"page, actions [HTTP, WebSocket]"| WP
```

## The containers

All are owned by this project, in this repository. The C++ ones are built
by the CMake build of `cpp/`, the web page is served as is from `web/`
([technology](technology.md#code-bases)).

| Container           | Perimeter                                                                                                                                                     | Imposed by                                                                  | Variants                   | Nodes                                              |
| ------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------- | -------------------------- | -------------------------------------------------- |
| `flight-controller` | Everything the drone does in flight: sensors, pilot commands, estimation, control, flight modes, failsafes, emergency stop, the drone's end of the data link. | The flight controller board, the only one wired to the sensors and the ESC. | `board`; `sim`, on Gazebo. | Flight controller board (`board`), laptop (`sim`). |
| `gateway`           | Carries the drone data between the UART of the flight controller and the Wi-Fi network.                                                                       | The Wi-Fi module, the only one on the Wi-Fi network.                        | None.                      | Wi-Fi module.                                      |
| `backend`           | The ground: the drones heard, the recording of every flight, and the server of the web page.                                                                  | The laptop.                                                                 | None.                      | Laptop.                                            |
| `web page`          | What the pilot sees and does.                                                                                                                                 | The browser, imposed by the [constraints](../specs/context.md#constraints). | None.                      | Browser.                                           |

## Nodes

| Node                    | What it is                                                                                                |
| ----------------------- | --------------------------------------------------------------------------------------------------------- |
| Flight controller board | The [board](../hardware/hardware.md#flight-controller-board), FreeRTOS.                                   |
| Wi-Fi module            | The [module](../hardware/hardware.md#wi-fi-module), ESP-IDF.                                              |
| Laptop                  | The [laptop](../hardware/hardware.md#laptop), Linux in the [devcontainer](../../.devcontainer/README.md). |
| Browser                 | Chrome, on the laptop.                                                                                    |

## Links

The contracts between two containers are decided by the components of
their ends. The contracts with the outside elements are in
[context](../specs/context.md#outside-elements).

| Link                            | Contract                                                                                                                                 |
| ------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------- |
| `flight-controller` - `gateway` | Decided by its components: [datalink](components/datalink.md#links).                                                                     |
| `gateway` - `backend`           | Decided by its components: [datalink](components/datalink.md#links); the same messages as `flight-controller` - `backend` in simulation. |
| `flight-controller` - `backend` | Decided by its components: [datalink](components/datalink.md#links). Simulation only.                                                    |
| `backend` - `web page`          | Decided by its components.                                                                                                               |
