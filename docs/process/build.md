# Build <!-- omit from toc -->

Read by: anyone who builds a container, adds one, or adds a toolchain, a
node or a third-party library.
Changed: when a preset, a target, a dependency or the build image changes,
after the owner's approval.

## Table of contents <!-- omit from toc -->

- [Build image](#build-image)
- [Presets](#presets)
- [Configuration](#configuration)
- [Targets](#targets)
- [Commands](#commands)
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

Every preset builds in Debug, at `-Og`: the binaries keep their debug
information, and are optimised only as far as debugging stays easy.
Neither the size nor the speed of the code needs more today. Debt: a
preset moves to a more optimised build when a container misses its timing
or its flash.

## Configuration

The values that the project sets for its whole build, the same for every
preset, are CMake variables in two files of `cpp/config/`:

- [default.cmake](../../cpp/config/default.cmake), committed: each value,
  its default, and what it does;
- `local.cmake`, not committed, optional: the values of one machine. It is
  read after `default.cmake`, so a value it sets wins.

A value is set in these files, not with `-D` on the command line, which
`default.cmake` would override.

## Targets

Each [container](../architecture/containers.md#the-containers), in each of
its variants, is one CMake target, which exists only in the preset of its
node. Nothing else selects what is built: no preset and no CMake option
chooses a container or a variant.

| Target                    | Preset      |
| ------------------------- | ----------- |
| `flight-controller-board` | `stm32f405` |
| `flight-controller-sim`   | `linux`     |
| `gateway`                 | `esp32c3`   |
| `backend`                 | `linux`     |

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

A library with code for the flight controller board may also have a check
of that code on the board, `<library>-board-check`, built by the
`stm32f405` preset and run with the J-Link and a debugger: the
`check.gdb` next to its sources says how.

The Wi-Fi module has one check program for every library,
`esp32c3-board-check`. ESP-IDF makes the image of one program per build,
the `gateway`: this target configures `cpp/` a second time, in a folder of
`build/esp32c3/board-check/`, where ESP-IDF makes the check program
instead ([CMakeLists.txt](../../cpp/CMakeLists.txt)). It is left out of
the build of every target, and out of the CI: it doubles the time of the
`esp32c3` build. The check of each library is a library of the `esp32c3`
preset, built with every target: the CI still compiles it.

## Third-party dependencies

A third-party library is a git submodule under `libs/`, pinned to a
commit, the C++ libraries the code links against included;
[.gitmodules](../../.gitmodules) lists them. What is too large or too tied
to the system to be a submodule is in the build image, pinned by the image:
the toolchains, ESP-IDF and gz-transport.

## Artefacts

Each preset builds in `cpp/build/<preset>/`, ignored by git. A program of
the laptop is an executable, `<target>`. A program of a board is
`<target>.elf`, and `<target>.bin`, its image to flash. On the Wi-Fi
module, ESP-IDF adds the bootloader and the partition table, and
`flash_project_args` gives the address of each image.

## Secrets

None.
