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

The tests of the whole link are a board check of every node of a path at
once: the speed test of
[datalink](../architecture/components/datalink.md#variants), on one of
its three paths, a node at each end, in the test program of each. On
`UART`, the two boards, wired; on `WIFI`, the Wi-Fi module and the ground,
`ground-speed-check` on the laptop, over the Wi-Fi network; on `CHAIN`,
the flight controller board and the ground, the Wi-Fi module relaying
between its UART and the Wi-Fi. It proves that no record is lost nor taken
twice, in each way that sends; the throughput it logs is measured, not
graded. The relay grades nothing: it passes once both ends appeared, and
logs its counters for the reader. A program whose node is not on the path
logs `skipped` and passes: the flight controller board on `WIFI`, the
ground on `UART`.

On `WIFI` and `CHAIN`, the board check of the Wi-Fi module joins the Wi-Fi
network of the [configuration](build.md#configuration) after the check of
`time`; a Wi-Fi that does not connect fails the check, and its test does
not run. It leaves out the check of `datalink` in memory, which runs on
`UART`: its 100 KB of static memory would leave the Wi-Fi too little
heap. Each path links only its own objects, so that a path holds no
memory for another. Each test, or the relay, prints the heap free before
its links start, then, at its end, the least heap ever free and the stack
each of its tasks left free.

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

| Test                             | Procedure                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                 | When                                                            |
| -------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------- |
| Board check                      | Flight controller board: flash the check, run its `check.gdb`, compare with the expected values written in it. Wi-Fi module: `scripts/flash.sh esp32c3 esp32c3-board-check`, then read its USB serial port (`scripts/logs.sh esp32c3`, reset the module): it ends with `PASSED` or `FAILED`. Its checks of `datalink` follow the path of the speed test, and fail unless the other end of the path runs its test program, as the speed tests below say.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                   | The code of a library for its board changes.                    |
| The speed test of the UART link  | Wire the two boards as [hardware](../hardware/hardware.md#wiring) says. Flash `stm32f405-board-check` on the flight controller board and `esp32c3-board-check` on the Wi-Fi module with `scripts/flash.sh`. In a terminal, `scripts/logs.sh esp32c3`, then reset the module; while it runs its first checks, about 10 s, in another, `scripts/logs.sh stm32f405`, which resets the board before the speed test of the module starts: a board or a module left running from a run before is met first, and makes the run fail. Each logs its report, then ends with `board check: PASSED` or `FAILED`, the module once its other checks are done. The path, `UART`, the way and the baud rate are set in [speed_test_settings.hpp](../../cpp/lib/datalink/tests/speed_test_settings.hpp), then both boards flashed again.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                  | The UART links of `datalink`, or the clocks of a board, change. |
| The speed test of the whole link | On the paths `WIFI` and `CHAIN`. Set the Wi-Fi network of the bench in `local.cmake` ([build](build.md#configuration)); the laptop on that network, its devcontainer on the network of the host ([setup](setup.md#what-the-setup-adds-to-the-build-image)). No `backend` nor simulated `flight-controller` runs: the ground of the test is the only `backend`, and its peer the only node of its type. Set the path and the way in [speed_test_settings.hpp](../../cpp/lib/datalink/tests/speed_test_settings.hpp), then build the three presets and `esp32c3-board-check`. Flash `esp32c3-board-check` on the Wi-Fi module and, for `CHAIN`, `stm32f405-board-check` on the flight controller board, wired as for the UART. For `CHAIN`, first `scripts/logs.sh stm32f405` in a terminal, which resets the board. Then, in the devcontainer, from `cpp/build/linux/check/linux/`, `./ground-speed-check`, which waits 60 s for its peer; in another terminal, `scripts/logs.sh esp32c3`, then reset the module: it joins the Wi-Fi within a few seconds, then waits 60 s for its peers. Each end logs its report, then its verdict: `board check: PASSED` or `FAILED` on a board, `ground-speed-check: PASSED` or `FAILED` on the laptop, which exits 0 or 1; the relay logs its counters, then `relay: ok` once both ends appeared. Run `WIFI`, then `CHAIN`, each one way, the other, then both ways, `CHAIN` at the baud rate the UART held; then set the settings back as committed. | The UDP links of `datalink`, its node layer, or `wifi` change.  |
| The discovery over UDP           | In the devcontainer, from `cpp/build/linux/check/linux/`, start several `discovery-check` at once, each given its type, the number of the others, and a time in seconds: `./discovery-check backend 4 10 & for i in 1 2 3 4; do ./discovery-check flight-controller 4 10 & done; wait`. No `backend` nor simulated `flight-controller` runs meanwhile: each would be one node more. The Wi-Fi module is off, or runs a program that does not join the Wi-Fi (the committed UART check does not): a module running the `WIFI` or `CHAIN` check counts as one more node and makes every `discovery-check` fail. Each logs the nodes that appear or are lost, then the nodes up, and ends with `discovery-check: PASSED`, exit 0, when exactly the others are up. One stopped and started again is lost by the others, and appears again under a new identity.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                         | `UdpLink`, or the discovery of `datalink`, changes.             |
| The logs of a board              | Flash the program of the board, then read its logs as [setup](setup.md#logs) says: its first line says that it started.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                   | The code of `diag` for that board changes.                      |
| A phase, bench                   | Play the phase on the bench, propellers removed, as the pilot.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                            | TBD: decided when the drone first plays a phase.                |
| A phase, free flight             | Fly the phase, as the pilot.                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                              | TBD: decided when the drone first flies.                        |
