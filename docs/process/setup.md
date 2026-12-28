# Developer setup <!-- omit from toc -->

Read by: a new developer, on their first day, and anyone who changes the
devcontainer, the editor settings or the local checks.
Changed: when a step, a tool, a local check or the AI setup changes, after
the owner's approval.

## Table of contents <!-- omit from toc -->

- [Getting started](#getting-started)
- [What the setup adds to the build image](#what-the-setup-adds-to-the-build-image)
- [Code model](#code-model)
- [Build, test, flash, debug](#build-test-flash-debug)
- [Logs](#logs)
- [Simulation](#simulation)
  - [Fly with the radio](#fly-with-the-radio)
- [Calibrate the IMU](#calibrate-the-imu)
- [Before a push](#before-a-push)
- [Hardware](#hardware)
- [AI assistants](#ai-assistants)

The setup is the devcontainer: VS Code opened in the toolchain image of
the [build](build.md#build-image), on the laptop. Nothing is installed on
the host but Docker, git, gh and VS Code.

## Getting started

From a clean machine to a passing build and test:

1. Clone the repository, with its submodules:
   `git clone --recurse-submodules https://github.com/Keyrim/drone-quadrille.git`.
2. Log in to the registry of the image, once per machine, then "Reopen in
   Container":
   [first start on a machine](../../.devcontainer/README.md#first-start-on-a-machine).
3. Log in to gh and Claude Code, once per machine, from inside the
   container: [gh and Claude Code](../../.devcontainer/README.md#gh-and-claude-code).
4. Build the `linux` preset and run the unit tests:
   [commands](build.md#commands).

## What the setup adds to the build image

The image holds every tool the build, the tests and the linters need. The
devcontainer adds only what a developer needs on top:

| Tool                                           | Where it comes from                                                                                      | Why not in the image                                        |
| ---------------------------------------------- | -------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------- |
| The VS Code extensions                         | [devcontainer.json](../../.devcontainer/devcontainer.json)                                               | Editor only.                                                |
| Claude Code                                    | Installed in each new container, `postCreateCommand`                                                     | It updates itself; a copy in the image is outdated at once. |
| SEGGER J-Link                                  | Downloaded once per developer: [J-Link](../../.devcontainer/README.md#j-link)                            | Its licence forbids redistributing it.                      |
| The display, the GPU and the sound of the host | `host.yml`, written at each start: [host](../../.devcontainer/README.md#host-name-display-gpu-and-sound) | They depend on the host.                                    |

The container runs on the network of the host: the beacons of the Wi-Fi
module, broadcast on the local network, must reach the programs of the
laptop, which a bridge network would stop. The firewall of the laptop, if
one runs, must let in UDP on the port of the discovery
(`QUADRILLE_DATALINK_PORT`) and on the ports of the data. The test of the
whole link needs a native Linux host; WSL2 is untested, and its mirrored
networking must be on
([the network of the host](../../.devcontainer/README.md#the-network-of-the-host)).

The logins and the settings of gh and Claude Code live in one Docker
volume per machine, which every clone shares and which survives rebuilds.

## Code model

clangd, from the image, gives the editor its code model and the
diagnostics of clang-tidy, with the configuration of the CI. It reads the
compile database of the preset picked in CMake Tools, which CMake Tools
copies to `cpp/compile_commands.json`; switching the preset switches the
database. [.vscode/settings.json](../../.vscode/settings.json) holds the
settings, and [cpp/.clangd](../../cpp/.clangd) what clangd must not take
from the compile commands.

## Build, test, flash, debug

One command each, in the devcontainer, from anywhere in the repository.
Each builds what it needs first.

| Action | Command                                   | Nodes                                  |
| ------ | ----------------------------------------- | -------------------------------------- |
| Build  | `scripts/build.sh <preset> [<target>...]` | Every preset.                          |
| Test   | `ctest --preset linux`, from `cpp/`       | Laptop.                                |
| Flash  | `scripts/flash.sh <preset> <target>`      | Flight controller board, Wi-Fi module. |
| Debug  | `scripts/debug.sh <preset> <target>`      | Laptop, flight controller board.       |

`scripts/build.sh` runs the [commands](build.md#commands) of the build,
with the environment of ESP-IDF loaded for `esp32c3`; with `--list`, it
lists the programs of the preset, which `flash.sh` and `debug.sh` offer
to pick from when no target is given. Started while another one builds the
same preset, it waits for it. Each script says in
its header how it does the rest. The Wi-Fi module is not debugged
step by step: the gateway does not need it today.

**Remove the propellers** before a flash or a debug of the flight controller board, and
before `scripts/logs.sh stm32f405`, which resets it, when the ESC is plugged on it:
[the manual tests](tests.md#manual-tests) say why.

In VS Code, the same commands are tasks
([tasks.json](../../.vscode/tasks.json)), and the debug of the laptop and
of the flight controller board is two launch configurations
([launch.json](../../.vscode/launch.json)) on the launch target of CMake
Tools. On the board, the debug shows the tasks of FreeRTOS as threads, and
RTOS Views lists them with their state and their stack. CMake Tools
builds `linux` and `stm32f405` from its status bar; `esp32c3` needs the
environment of ESP-IDF, which its tasks load.

## Logs

Each program writes its logs to the link of its node to the PC
([diag](../architecture/components/diag.md)), where they are read with:

| Node                    | Read with                                                                                                                                                                                                                                                                       |
| ----------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Laptop                  | The console; in simulation, the logs of every program reach `backend-<Unix seconds>.log`, in the folder given as the first argument of the `backend`, relative to its working directory, `logs` by default. Its telemetry files are in that folder too, below.                  |
| Flight controller board | `scripts/logs.sh stm32f405`: RTT, through the J-Link; the board is reset, [propellers removed](#build-test-flash-debug), its logs show from the first line. The keys typed go to its program, each at once, with no Enter; the header of the script says which it sends itself. |
| Wi-Fi module            | `scripts/logs.sh esp32c3`: its USB serial port, in picocom; reset the module to see the first lines. The messages of ESP-IDF come there too.                                                                                                                                    |

When the `backend` runs on the network of the Wi-Fi module, the lines of
the flight controller board and of the Wi-Fi module reach the log of the
ground too, each with the type and the identity of its node, and `+` then
the system time of the node as display time, until the ground gives the
node its offset ([diag](../architecture/components/diag.md#the-log-of-the-ground)).
A Wi-Fi module with no network in the configuration logs the error on its
USB port and runs without `datalink`.

The telemetry of each drone is written beside the log of the ground, one CSV
file per drone and per start of the drone, in the same folder:
`telemetry-<Unix seconds>-<identity>-<start>.csv`. The first line names the
columns, the others are rows, a cell empty when its group was not sent in the
row. Any spreadsheet opens it, and so does `pandas.read_csv` or a plotting
tool; a file is written as the rows come, so it may be opened while the
`backend` runs. Which groups are sent, and at what rate, is the YAML file,
`telemetry.yaml` in the working directory of the `backend`, or the path given as
its second argument: `cpp/config/telemetry.yaml` is the example, which turns on the
groups of the sensors, of the radio, of `flight` and of the attitude, with, on the board only,
that of the voltage of the battery and, in simulation only, those of the
[exact state](../architecture/components/sim.md#the-exact-state).
Save the file, and the `backend` sends the new rates to every drone within a
second; its log of the ground says if the file is refused
([telemetry](../architecture/components/telemetry.md#the-store-and-the-yaml-file)).

## Simulation

To run the simulation, in the devcontainer, start Gazebo, then the `backend`,
then `flight-controller-sim`, each in a terminal of its own. The last one joins
the drone of Gazebo, which then
[waits for it at each step](../architecture/components/sim.md#the-step). `--filter` picks
the [filter of attitude](../architecture/components/attitude.md#variants) that flies. It ends
in failure when no Gazebo answers, when Gazebo is closed, when the world is
reset, or when it answers a step too late
([joining and leaving](../architecture/components/sim.md#joining-and-leaving)).
One program has the drone at a time: stop it before you start a check below. A
breakpoint of more than 1 s ends the flight of the program, while Gazebo goes on:
start the program again.

```sh
scripts/gazebo.sh --world <world> [--headless]
scripts/backend.sh [<folder of the logs> [<YAML file of telemetry>]]
cpp/build/linux/app/flight-controller/sim/flight-controller-sim [--filter simple|kalman]
```

Without `--world`, `scripts/gazebo.sh` prints the list of the worlds. `flight` is that of the
checks below; [the others](../architecture/components/sim.md#the-other-worlds) are to fly in. The
first start of one of those downloads it, and shows the progress. What is downloaded is kept in
`cpp/.cache/gazebo/`, out of git: delete that folder to get the room back.

The script builds the plugins of Gazebo, then opens its window on the
[simulated drone](../architecture/components/sim.md#the-drone-and-the-world), or
runs without it, with `--headless`: the onboard view is still drawn, with no display. In
the window:

- **See from the drone**: the large view on the left is that of its camera. It grows with
  the window.
- **Read the sticks**: over the bottom of that view, two squares show the sticks of the
  radio: the throttle and the yaw on the left, the pitch and the roll on the right. The
  throttle goes from 0 to 100, the others from -50 to 50. Without sticks, it says why:
  - `RADIO LOST`: the radio is off, unplugged or silent; or the gamepad is unplugged; or a
    radio was just plugged in, and none of its sticks has moved yet. The drone has cut its
    motors;
  - `NO RADIO: MOVE A STICK`: none has said anything since the program started. A radio
    that is on says nothing before something moves. With the gamepad, there is nothing to
    move: it is not plugged in, or another program holds it;
  - `NO DRONE`: no program flies the drone: start [one](#fly-with-the-radio);
  - `PAUSED`: Gazebo is paused: the arrow at the bottom left starts it.
- **Push the drone**: in the 3D view, at the bottom right, hold Ctrl and drag it, with the
  right button to move it, with the left one to turn it. This view stays behind the drone,
  so the drone keeps moving as long as the mouse pulls it, and the mouse does not move the
  view.
- **Start again**: the round arrow at the bottom left puts the world back at its start,
  paused. It ends a `flight-controller-sim` that runs
  ([time](../architecture/components/sim.md#time)): start it again.

`scripts/backend.sh` builds the `backend`, then runs it. With no argument, the logs go to `logs/`
at the root of the repository and the rates are those of the example, `cpp/config/telemetry.yaml`,
whatever the folder it is started from.

To fly the drone with nobody at the radio, from a file of stick moves, and record the flight:
`scripts/play.sh`, which starts the three programs itself ([sequences](sequences.md#play)).

To see the attitude that the code of the drone estimates, next to the exact one, start
Gazebo on `flight`, then this, and move the drone:

```sh
cpp/build/linux/check/linux/attitude-sim-check
```

To give the filter of the attitude a recorded flight again, without Gazebo, after a change of
its settings for instance:

```sh
cpp/build/linux/check/linux/attitude-replay-check logs/sequences/<run>/<sequence>/telemetry.csv
```

To cut the motors and turn each one by the code of the drone, and check the speeds of the
rotors, start Gazebo on `flight`, then this:

```sh
cpp/build/linux/check/linux/motor-sim-check
```

To measure what the lockstep costs Gazebo, the code of the drone in the loop, start
Gazebo on `flight` with `--headless`, then this, on a laptop that does nothing else:

```sh
cpp/build/linux/check/linux/lockstep-sim-check [--seconds <n>]
```

[The manual tests](tests.md#manual-tests) say what each logs, and what is expected.

SIGINT or SIGTERM stops a program cleanly. The drone and the `backend`
find each other by the beacons each broadcasts to the port of the
discovery, `QUADRILLE_DATALINK_PORT` of
[default.cmake](../../cpp/config/default.cmake)
([datalink](../architecture/components/datalink.md#the-transports)). The
simulated drone logs from info up: its debug lines, `heartbeat <n>` every
second among them, show once the level is changed in
[simulated_drone.cpp](../../cpp/app/flight-controller/sim/simulated_drone.cpp).

### Fly with the radio

Switch the [FPV radio](#hardware) on and plug it into the laptop over USB, or plug the
[gamepad](#hardware) in, then run, each in a terminal of its own:

```sh
scripts/gazebo.sh --world flight
scripts/fly.sh
```

`scripts/fly.sh` builds `flight-controller-sim`, then runs it. When another program has the
drone, it says so, and ends. The `backend` is needed only to record the telemetry.

With the radio and the gamepad both there, the last one plugged in flies, whatever the other
one sends. **Plugging one in during a flight makes the drone fall**: the drone takes it for a
loss of the radio, and asks for a new gesture to arm. Unplugging the one that does not fly
changes nothing.

| Command     | Radio                             | Gamepad                                                                                     |
| ----------- | --------------------------------- | ------------------------------------------------------------------------------------------- |
| Throttle    | Left stick, up and down           | Right trigger: released, it is at 0                                                         |
| Yaw         | Left stick, to the side           | Left stick, to the side                                                                     |
| Pitch, roll | Right stick                       | Right stick                                                                                 |
| Arm switch  | Switch A                          | LB: a press puts it on, the next one off                                                    |
| Mode switch | Switch B                          | Y: a press puts it on angle, the next one on acro. It is on acro when the gamepad is taken  |

- **Arm**: with the radio, move a stick, as it says nothing until something moves. With the
  throttle down, put the arm switch off, then on: with the gamepad, which starts with it off,
  move a stick, then press LB ([the arming](../architecture/components/flight.md#the-arming)). LB
  pressed before anything else has moved does not count: press it again. When the drone refuses
  to arm, the switch is on all the same: press LB twice to try again.
- **Fly**: the [sticks](../architecture/components/flight.md#the-sticks) are those of the mode
  in which the drone was armed. In acro, it does not level itself. It hovers at about 14 % of
  the throttle. The arm switch off cuts the motors.
- **If nothing moves**: Gazebo may be paused, which its window says, and no log does. A
  program started then logs `attitude: starting`, and no `ready` until Gazebo goes on.
- **After a crash**: press Enter. The program stops, the drone is put back at its
  start once it rests, and a new program starts: arm it again.
- **End**: Ctrl-C stops the program, and the motors with it.

## Calibrate the IMU

`scripts/calibrate-imu.sh` finds the values of `DRONE_IMU_CONFIG`
([imu](../architecture/components/imu.md#the-correction)) again. It takes about
2 minutes, with the laptop and the J-Link, outside, at a few metres from cars and
from anything made of iron: the compass sees them. Do it when the GY-86 board is
changed or moved on the drone, or when something magnetic is added near it.

1. **Remove the propellers**: the script flashes the board
   ([why](tests.md#manual-tests)). Fix the GY-86 on the drone, the battery and the
   motors in place: the compass sees them, and the level is that of the GY-86 on the
   drone. Done on the GY-86 alone, it is done again once it is fixed.
2. Put the drone on level ground, as it lands, and run the script. It flashes
   `imu-calibration-record`, then follows the measures live: it says each gesture
   once it has seen the one before, with a beep, and says when a face is not a new
   one.
3. Do not touch the drone: the offsets of the gyroscope, and the level.
4. Show its five other faces up, each held still against something until the beep:
   the accelerometer.
5. Turn it slowly in every direction, upside down too, until the beep: the compass,
   and the scale of the gyroscope. Turn it around itself, not at arm's length. It
   lasts 30 s at least, and the script tells how many of 8 directions it saw.

It prints the quality of each value, then the values: write them in
[drone_imu_config.hpp](../../cpp/lib/imu/include/imu/stm32f405/drone_imu_config.hpp)
in the place of the ones before, with the day and the place. When the record is
not good enough, it prints what to do again instead. It names each face on the
drone and on the GY-86 ([mounting](../hardware/hardware.md#gy-86-board)). The
record stays in `cpp/build/imu-calibration/`, and `scripts/imu_calibration.py`
computes the values from it again. The board keeps the recording program: flash
the one it had.

## Before a push

The lint scripts, `scripts/lint-*.sh`, pass in the devcontainer
([CONTRIB-2](../../rules/contributing.md#contrib-2-lint-before-pushing)):
the CI runs the same. They are run by hand: no git hook runs them.

The unit tests pass too, run by hand the same way
([tests](tests.md#before-a-change-is-accepted)).

## Hardware

`/dev` of the host is mounted live in the container: a probe or a board
plugged in after the start is seen. What reaches each device, and the
udev rules of the host, are in
[J-Link](../../.devcontainer/README.md#j-link) and
[docker-compose.yml](../../.devcontainer/docker-compose.yml).

| Hardware                | Reached through                       |
| ----------------------- | ------------------------------------- |
| Flight controller board | The J-Link probe, over raw USB.       |
| Wi-Fi module            | Its USB serial and JTAG, `ttyACM`.    |
| FPV radio               | Its joystick device, in `/dev/input`. |
| Gamepad                 | Its joystick device, in `/dev/input`. |

The input devices of the host belong to its `input` group, which the
container does not have: the FPV radio and the gamepad are opened through
the access the host gives to the user of its session, uid 1000, as `dev`.
Over Bluetooth, or with its wireless dongle, the gamepad is not supported.

To see what the FPV radio or the gamepad gives over USB, plug it into the
laptop, the radio switched on, then run:

```sh
cpp/build/linux/check/linux/rc-usb-check
```

It writes a line ten times a second: each axis, the buttons pressed, the
channels and the commands that [rc](../architecture/components/rc.md#the-usb-radio)
makes of them. Those of the FPV radio start once it has reported something: move a
stick if none comes. With both plugged in, it shows the last one plugged in, as `rc`
does. With neither, it says so, and shows another joystick if there is one. With none,
or while another program holds what is there, it says so and waits. Ctrl-C ends it.
The [manual test](tests.md#manual-tests) says what to move, and what
is expected.

## AI assistants

[AGENTS.md](../../AGENTS.md), at the root, is the entry point of every
assistant: what it loads at every session, and what it loads and how it
works for each kind of task. The auto memory of Claude Code is turned off
once per machine, in its user settings, in the config volume of the
devcontainer: `"autoMemoryEnabled": false` in
`~/.tool-config/claude/settings.json`.
