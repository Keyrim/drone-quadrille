# Build <!-- omit from toc -->

Read by: anyone who builds a container, adds one, or adds a toolchain, a
node or a third-party library.
Changed: when a preset, a target, a dependency or the build image changes,
after the owner's approval.

## Table of contents <!-- omit from toc -->

- [Build image](#build-image)
- [Presets](#presets)
- [Configuration](#configuration)
- [Message ids](#message-ids)
- [Targets](#targets)
- [Commands](#commands)
- [Compiler cache](#compiler-cache)
- [Third-party dependencies](#third-party-dependencies)
- [Artefacts](#artefacts)
- [Secrets](#secrets)

Only `cpp/` is built. `web/` is served as is
([technology](../architecture/technology.md#choices)).

## Build image

Every build runs in the toolchain image, the one the devcontainer opens and
the CI runs in: [.devcontainer/README.md](../../.devcontainer/README.md)
says what it holds and how it is tagged.

## Presets

`cpp/` is one CMake build with one preset per
[node](../architecture/containers.md#nodes) that runs C++. A preset picks
the toolchain of its node and nothing else.

| Preset      | Node                    | Toolchain                                    |
| ----------- | ----------------------- | -------------------------------------------- |
| `linux`     | Laptop                  | The GCC of the image.                        |
| `stm32f405` | Flight controller board | `arm-none-eabi`, Cortex-M4F, hard float.     |
| `esp32c3`   | Wi-Fi module            | ESP-IDF, included as a CMake library.        |

On `esp32c3`, the build includes `idf.cmake` from ESP-IDF and calls
`idf_build_process()`, rather than being an `idf.py` project: the Wi-Fi
module builds with the same commands as the other nodes. ESP-IDF then has
one configuration (`sdkconfig`) for the whole preset, and makes the image
of one program per build: the `esp32c3` preset has one target. Its program
is declared in the directory of `cpp/` itself, where ESP-IDF requires it
([CMakeLists.txt](../../cpp/CMakeLists.txt) says why).

ESP-IDF builds only the components that
[node.cmake](../../cpp/node/esp32c3/node.cmake) names, with those they
require; none is fetched from the registry of components. What the
project sets in the configuration of ESP-IDF, and why, is in
[sdkconfig.defaults](../../cpp/node/esp32c3/sdkconfig.defaults); the rest
keeps the defaults of ESP-IDF. A change to `sdkconfig.defaults` reaches
the build only once `cpp/build/esp32c3` is removed: ESP-IDF keeps the
values of the `sdkconfig` it generated there.

Every preset builds in Debug, at `-Og`: the binaries keep their debug
information, and are optimised only as far as debugging stays easy.
The Wi-Fi module is the exception, as its processor bounds the throughput of
[datalink](../architecture/components/datalink.md#limitations): there,
ESP-IDF is built for speed, by `sdkconfig.defaults`, and `datalink` at `-O2`,
by its `CMakeLists.txt`. Debt: another preset moves to a more optimised build
when a container misses its timing or its flash.

## Configuration

The values that the project sets for its whole build, the same for every
preset, are CMake variables in two files of `cpp/config/`:

- [default.cmake](../../cpp/config/default.cmake), committed: each value,
  its default, and what it does;
- `local.cmake`, not committed, optional: the values of one machine. It is
  read after `default.cmake`, so a value it sets wins.

A value is set in these files, not with `-D` on the command line, which
`default.cmake` would override.

The Wi-Fi network that the Wi-Fi module joins is two of these values,
`QUADRILLE_WIFI_SSID` and `QUADRILLE_WIFI_PASSWORD`, empty in
`default.cmake`, which leaves the Wi-Fi off; the CI builds with both
empty. A machine that joins a network sets them in its `local.cmake`. They
reach a program that starts a `WifiManager` by a header,
`wifi/wifi_values.hpp`, that `quadrille_wifi_values()`
([wifi_values.cmake](../../cpp/cmake/wifi_values.cmake)) makes in the
build directory of its target, its strings escaped for C: any character of
a password survives, where a compile definition would break on a quote or
a semicolon.

## Message ids

Every id of a message that goes through
[datalink](../architecture/components/datalink.md#the-envelope-and-the-ids)
is in one file, the registry,
[message-ids.txt](../../cpp/config/message-ids.txt): one line per id, with
its message, the component that owns it, and whether it is used, retired
or reserved; its header says the format and which ids go to whom. An id
retired stays in the registry
([R-5](../../rules/global.md#r-5-identifiers-are-never-deleted)). The id of
a message is set by the `msgid` option of nanopb, in the `.options` next to
its `.proto`.

`scripts/lint-message-ids.sh`, one of the lint scripts, checks the
registry against the `.options` of `cpp/`; its header says what fails it.
It runs before a push ([setup](setup.md#before-a-push)) and in the CI, as
the other lint scripts.

## Targets

Each [container](../architecture/containers.md#the-containers), in each of
its variants, is one CMake target or two, which exist only in the preset of its
node. Nothing else selects what is built: no preset and no CMake option
chooses a container or a variant.

| Target                       | Preset      |
| ---------------------------- | ----------- |
| `flight-controller-board`    | `stm32f405` |
| `flight-controller-sim`      | `linux`     |
| `flight-controller-scripted` | `linux`     |
| `gateway`                    | `esp32c3`   |
| `backend`                    | `linux`     |

One variant has two targets, `sim` of the flight controller, which differ by who flies the drone:
the pilot, with the radio, for `flight-controller-sim`, a [file of stick moves](sequences.md) for
`flight-controller-scripted`. The rest is one library, `flight-controller-sim-body`
([simulated_drone.hpp](../../cpp/app/flight-controller/sim/simulated_drone.hpp)).

The test programs of the boards are targets of their preset too, beside
the containers: the board checks of [Commands](#commands). The laptop has
nine, of the `linux` preset, built with every target, run by hand as
[tests](tests.md#manual-tests) says:

- `discovery-check`, a node of
  [datalink](../architecture/components/datalink.md#the-transports) over
  UDP that tells the nodes it finds;
- `ground-speed-check`, the ground end of the speed test of
  [datalink](../architecture/components/datalink.md#variants), on the path
  of its settings;
- `telemetry-sim-check`, the drone of the checks of
  [telemetry](../architecture/components/telemetry.md#the-test-programs),
  which publishes planned data;
- `telemetry-ground-check`, the ground of those checks, against
  `telemetry-sim-check` or the board's `telemetry-board-check`;
- `telemetry-load-check`, the ground that measures the throughput of the
  telemetry of either;
- `attitude-sim-check` and `motor-sim-check`, the checks of
  [attitude](../architecture/components/attitude.md) and of
  [motor](../architecture/components/motor.md) on the drone of Gazebo;
- `attitude-replay-check`, which gives each filter of `attitude` a recorded flight again;
- `lockstep-sim-check`, the measure of what
  [the lockstep](../architecture/components/sim.md#the-link-with-gazebo) costs
  Gazebo;
- `flight-sim-check`, which flies that drone by a script, with the components of
  `flight-controller-sim`;
- `rc-usb-check`, which shows what the
  [USB radio](../architecture/components/rc.md#the-usb-radio) gives.

`sim` is built by its own targets, in
[CMakeLists.txt](../../cpp/lib/sim/CMakeLists.txt), on `linux` only:
`quadrille-sim` for the program of a drone, `quadrille-sim-plugin`, the shared
library that Gazebo loads, and `quadrille-sim-link`, which both link.

`telemetry` is built by its own targets, in
[CMakeLists.txt](../../cpp/lib/telemetry/CMakeLists.txt): `quadrille-telemetry`
for every preset, `quadrille-telemetry-ground` for the `backend`, on `linux`
only, and `telemetry-board-check`, the check of the board, of the
`stm32f405` preset.

## Commands

From a clean checkout, in the devcontainer:

```sh
git submodule update --init --recursive
cmake --preset <preset>
cmake --build --preset <preset> --target <target>
```

Without `--target`, every target of the preset is built. The `esp32c3`
preset needs the environment of ESP-IDF, its compiler and its Python,
loaded first in the shell: `get_idf`.

The unit tests are built by the `linux` preset, one program per library,
and run with:

```sh
ctest --preset linux
```

The preset runs several tests at once, as many as
[CMakePresets.json](../../cpp/CMakePresets.json) says: the longest ones
wait on real time more than they compute. A test shares nothing with the
others, neither a port nor a file.

A library with code for the flight controller board may also have a check
of that code on the board, `<library>-board-check`, built by the
`stm32f405` preset:

- `time-board-check` and `datalink-board-check`, read with the J-Link and
  a debugger: the `check.gdb` next to their sources says how;
- `imu-board-check`, `attitude-board-check`, `baro-board-check`,
  `rc-board-check`, `esc-board-check`, `motor-board-check`,
  `led-board-check` and `telemetry-board-check`, test programs that log over RTT, read as the
  [logs](setup.md#logs) of the board are, and run as their
  [manual tests](tests.md#manual-tests) say:
  `imu` on the GY-86; `attitude` over `imu`, on the GY-86; `imu` and `baro`
  together on the shared I2C1 bus; `rc` alone, on UART4; `esc` alone, then
  `motor` over `esc`, on the ESC, whose motors both turn,
  [propellers removed](tests.md#motors-on-the-bench); `led` alone, on the LEDs
  of the board; `telemetry` with a Wi-Fi module and `telemetry-ground-check` or
  `telemetry-load-check`, as
  [telemetry](../architecture/components/telemetry.md#the-test-programs)
  says.

Beside them, the flight controller board has a test program,
`stm32f405-board-check`, for the checks that log their results and are
not a program of their own: the speed test of
[datalink](../architecture/components/datalink.md#variants) over its UART
link, on the paths that reach the board, `UART` and `CHAIN`. It runs them
in a task and logs each result over RTT, read as its
[logs](setup.md#logs) are. The check of each library is a library of the
`stm32f405` preset, `datalink-stm32f405-check` for `datalink`, and the
program is built with every target: the CI compiles it.

The laptop has a test program for the speed test of
[datalink](../architecture/components/datalink.md#variants) too,
`ground-speed-check`: its ground end, on the paths that reach the ground,
`WIFI` and `CHAIN`. It runs in the devcontainer, which is on the network
of the host, from `cpp/build/linux/check/linux/`, with no argument:

```sh
./ground-speed-check
```

It logs its report on its standard output, and exits 0 when its test
passed, or when the ground is not on the path. Its test is a library of
the `linux` preset, `datalink-linux-check`, and the program is built with
every target: the CI compiles it, and does not run it.

The Wi-Fi module has one check program for every library,
`esp32c3-board-check`: the check of `time`, then the checks of `datalink`
on the path of the speed test ([tests](tests.md#levels)): on `UART`, the
scenario in memory and the speed test of its UART link; on `WIFI` and
`CHAIN`, the check of `wifi`, which joins the network, then the speed test
over UDP, or the relay. It prints its results on the USB serial port of
the module, read as its [logs](setup.md#logs) are. ESP-IDF makes the
image of one program per build, the `gateway`: this target configures
`cpp/` a second time, in a folder of `build/esp32c3/board-check/`, where
ESP-IDF makes the check program instead
([CMakeLists.txt](../../cpp/CMakeLists.txt)). It is left
out of the build of every target, whose time it doubles; the CI builds it
by its name, after every target, and the cache of the compiler
([below](#compiler-cache)) makes it cheap. The check of each library is a
library of the `esp32c3` preset, built with every target.

## Compiler cache

The CI compiles through ccache, which is in the image, and keeps its cache
from run to run: a fresh checkout compiles only what changed. CMake takes
it from the environment, `CMAKE_C_COMPILER_LAUNCHER` and
`CMAKE_CXX_COMPILER_LAUNCHER`, set by
[ci.yml](../../.github/workflows/ci.yml): no preset sets it, so a build by
hand compiles without it unless the shell sets them.

The job that [plays the flight sequences](sequences.md#in-the-ci) builds in
the `linux` preset too: it restores the cache of the `linux` build and saves
none, so that the cache has one writer.

## Third-party dependencies

A third-party library is a git submodule under `libs/`, pinned to a
commit, the C++ libraries the code links against included;
[.gitmodules](../../.gitmodules) lists them. What is too large or too tied
to the system to be a submodule is in the build image, pinned by the image:
the toolchains, ESP-IDF, the libraries of Gazebo, and `protoc` with the Python
`protobuf` module for nanopb.

yaml-cpp, which parses the YAML file of the rates of
[telemetry](../architecture/components/telemetry.md#the-store-and-the-yaml-file)
and the [flight sequences](sequences.md), is one of those submodules too, built
in the `linux` preset only, as a library, with its own flags.

nanopb, the Protocol Buffers of the messages between the drone and the
ground, is one of those submodules. Its generator runs in the build with
`/usr/bin/python3`, the Python of the image, which has `protobuf`,
installed with `protoc` by its
[Dockerfile](../../.devcontainer/image/Dockerfile): the Python of ESP-IDF,
first on the path in the `esp32c3` preset, has not.

Boost.SML, the state machine of
[flight](../architecture/components/flight.md#the-states), is one of those
submodules: one header, included as a header of the system by the target
`boost-sml` of [CMakeLists.txt](../../cpp/CMakeLists.txt), and nothing to
build. It brings a `.clang-tidy` of its own, with a key that clang-tidy 21 does
not know: the lint says so for each file that includes it, and does not fail.

## Artefacts

Each preset builds in `cpp/build/<preset>/`, ignored by git. A program of
the laptop is an executable, `<target>`. A program of a board is
`<target>.elf`, and `<target>.bin`, its image to flash. On the Wi-Fi
module, ESP-IDF adds the bootloader and the partition table, and
`flash_project_args` gives the address of each image.

## Secrets

The password of the Wi-Fi network
([Configuration](#configuration)): in `local.cmake`, a variable and not a
cache entry of CMake, then in the build directory, in the header made from
it and in what is compiled from it, and in the image of the Wi-Fi module.
None of them is committed, and the code never logs it.
