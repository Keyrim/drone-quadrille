# Tests <!-- omit from toc -->

Read by: anyone who writes a test, changes what a level proves, or checks
a quality goal.
Changed: when a level, a test bench or a manual test changes, after the
owner's approval.

## Table of contents <!-- omit from toc -->

- [Levels](#levels)
- [Test doubles](#test-doubles)
- [Before a change is accepted](#before-a-change-is-accepted)
- [Quality goals](#quality-goals)
- [Manual tests](#manual-tests)

## Levels

| Level       | What it proves                                                                                 | Runs on                                          | Command                                                                                                                     |
| ----------- | ---------------------------------------------------------------------------------------------- | ------------------------------------------------ | --------------------------------------------------------------------------------------------------------------------------- |
| Unit        | A library alone, its code for a board replaced by its code for the laptop or by a test double. | The laptop alone, in the devcontainer or the CI. | `ctest --preset linux`, from `cpp/`.                                                                                        |
| Board check | The code of a library for one board, on that board.                                            | The board, on the bench, through its probe.      | `<library>-board-check`, run as its `check.gdb` says; the test program of each board, as [manual tests](#manual-tests) say. |
| Simulation  | A phase of the [story](../specs/scenarios/scenarios.md), through the containers.               | The simulation platform.                         | TBD.                                                                                                                        |
| Bench       | A phase of the story, on the real hardware, propellers removed.                                | The bench platform.                              | By hand: [manual tests](#manual-tests).                                                                                     |
| Free flight | A phase of the story, flown.                                                                   | The free flight platform.                        | By hand: [manual tests](#manual-tests).                                                                                     |

A unit test is a GoogleTest program per library
([CPP-20](../../rules/coding-rules/cpp.md#cpp-20-unit-tests-with-googletest)).
The libraries of `sim` are tested against gz-transport in the same
process, the test playing Gazebo: no Gazebo server runs.

A board check is a program of the board preset, built next to the
library it checks, and read with a debugger: it records its results in a
variable that the `check.gdb` prints, with the values expected
([time](../../cpp/lib/time/tests/stm32f405/check.gdb)). It is not run by
the CI, which has no board. A check that logs its results instead runs in
the test program of the board, `stm32f405-board-check`, read in its logs.

On the Wi-Fi module, which is not debugged, one board check runs the
checks of every library one after the other, and prints each result next
to the value expected on its USB serial port. The check of a library
stays in its `tests/<node>/`; how the programs are built is in
[build](build.md#commands).

The test between the two boards is a board check of both at once: the
speed test of the UART link of
[datalink](../architecture/components/datalink.md#variants), a node on
each board, in the test program of each, the boards wired. It proves that
no record is lost nor taken twice, in each way that sends; the throughput it logs is
measured, not graded.

TBD: how the simulation level runs, and what it reads to pass or fail;
blocked by the design of the simulation, not done yet.

## Test doubles

- The variant for the laptop of a driver, when it behaves as on the
  board: `SteadyClockDriver` for the clocks.
- A double written in the `tests/` of the library, when the test drives
  what the driver would: `ManualClockDriver`, whose time moves only when
  the test says so; `ManualDatalinkDriver`, whose thread is the test;
  `MemoryLink`, the links of `datalink` in memory, which lose or damage
  the frames the test says.
- The test itself in the place of Gazebo, for `sim`.

No mocking framework: every double is written by hand.

## Before a change is accepted

The CI builds every preset and runs the unit tests; a failure blocks the
merge ([CI](../../.github/workflows/ci.yml)). Before a push, the unit
tests pass in the devcontainer, as the lint scripts do.

A change to the code of a library for a board runs the board check of
that library, by hand, on the board. A fixed bug gets its test
([CPP-23](../../rules/coding-rules/cpp.md#cpp-23-a-fixed-bug-gets-its-test)).

## Quality goals

How each [quality goal](../specs/context.md#quality-goals) is verified.

| Goal                | Verified by                                                                                                                                                                                                    |
| ------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| QG-1. Safety        | The stop delay, measured on the bench with a logic analyser, from the gesture on the radio link to the motor cut on the DShot lines. Each failsafe trigger, provoked on the bench.                             |
| QG-2. Testability   | The timeouts under accelerated and paused time: the unit tests of `time` and of `sim`. TBD: each phase played in simulation; blocked by the design of the simulation.                                          |
| QG-3. Observability | The delay from power-up to the drone seen on the ground, read in the logs of the ground. TBD: the recording after a loss of the data link, and an error raised then cleared; blocked by `recorder` and `diag`. |
| QG-4. Multi-drone   | Not verified: nothing yet exchanges with several drones. TBD; blocked by a launcher of several simulated drones.                                                                                               |

## Manual tests

| Test                            | Procedure                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                              | When                                                            |
| ------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | --------------------------------------------------------------- |
| Board check                     | Flight controller board: flash the check, run its `check.gdb`, compare with the expected values written in it. Wi-Fi module: `scripts/flash.sh esp32c3 esp32c3-board-check`, then read its USB serial port (`scripts/logs.sh esp32c3`, reset the module): it ends with `PASSED` or `FAILED`, and fails its speed test unless the flight controller board runs its test program, as the next test says.                                                                                                                                                                                                                                                                                                                                                                                                 | The code of a library for its board changes.                    |
| The speed test of the UART link | Wire the two boards as [hardware](../hardware/hardware.md#wiring) says. Flash `stm32f405-board-check` on the flight controller board and `esp32c3-board-check` on the Wi-Fi module with `scripts/flash.sh`. In a terminal, `scripts/logs.sh esp32c3`, then reset the module; while it runs its first checks, about 10 s, in another, `scripts/logs.sh stm32f405`, which resets the board before the speed test of the module starts: a board or a module left running from a run before is met first, and makes the run fail. Each logs its report, then ends with `board check: PASSED` or `FAILED`, the module once its other checks are done. The way and the baud rate are set in [speed_test_settings.hpp](../../cpp/lib/datalink/tests/speed_test_settings.hpp), then both boards flashed again. | The UART links of `datalink`, or the clocks of a board, change. |
| The discovery over UDP          | In the devcontainer, from `cpp/build/linux/check/linux/`, start several `discovery-check` at once, each given its type, the number of the others, and a time in seconds: `./discovery-check backend 4 10 & for i in 1 2 3 4; do ./discovery-check flight-controller 4 10 & done; wait`. No `backend` nor simulated `flight-controller` runs meanwhile: each would be one node more. Each logs the nodes that appear or are lost, then the nodes up, and ends with `discovery-check: PASSED`, exit 0, when exactly the others are up. One stopped and started again is lost by the others, and appears again under a new identity.                                                                                                                                                                      | `UdpLink`, or the discovery of `datalink`, changes.             |
| The logs of a board             | Flash the program of the board, then read its logs as [setup](setup.md#logs) says: its first line says that it started.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                | The code of `diag` for that board changes.                      |
| A phase, bench                  | Play the phase on the bench, propellers removed, as the pilot.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                         | TBD: decided when the drone first plays a phase.                |
| A phase, free flight            | Fly the phase, as the pilot.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                           | TBD: decided when the drone first flies.                        |
