# C++ rules <!-- omit from toc -->

Read by: anyone who writes or reviews code or CMake in `cpp/`.
Changed: by explicit decision in conversation, after the owner's approval.

## Table of contents <!-- omit from toc -->

- [Layout](#layout)
- [Rules](#rules)
  - [CPP-1. Formatted by clang-format](#cpp-1-formatted-by-clang-format)
  - [CPP-2. Named as ACT-Cpp-Packages](#cpp-2-named-as-act-cpp-packages)
  - [CPP-3. Clean for clang-tidy](#cpp-3-clean-for-clang-tidy)
  - [CPP-4. No compiler warning](#cpp-4-no-compiler-warning)
  - [CPP-5. No exception thrown](#cpp-5-no-exception-thrown)
  - [CPP-6. No RTTI on a board](#cpp-6-no-rtti-on-a-board)
  - [CPP-7. No dynamic allocation on a board once started](#cpp-7-no-dynamic-allocation-on-a-board-once-started)
  - [CPP-8. A target selects a container](#cpp-8-a-target-selects-a-container)
  - [CPP-9. A node folder builds and boots only](#cpp-9-a-node-folder-builds-and-boots-only)
  - [CPP-10. No preprocessor condition on a node or a variant](#cpp-10-no-preprocessor-condition-on-a-node-or-a-variant)
  - [CPP-11. A header is documented with Doxygen](#cpp-11-a-header-is-documented-with-doxygen)

These rules cover the C++ and the CMake of `cpp/`.

## Layout

```text
cpp/
  CMakeLists.txt, CMakePresets.json   the build (docs/process/build.md)
  .clang-format, .clang-tidy          links to those of libs/ACT-Cpp-Packages
  cmake/                              the toolchain files
  node/<node>/                        what a program needs to build and boot on a node
  app/<container>/                    the program of a container with no variant
  app/<container>/<variant>/          the program of each variant of a container
```

TBD: where a component lives; blocked by the physical components.

## Rules

### CPP-1. Formatted by clang-format

Every C++ file is formatted by clang-format, with `cpp/.clang-format`, the
configuration of ACT-Cpp-Packages.

Why: no review time spent on the layout of the code.

Check: `scripts/lint-cpp.sh`.

### CPP-2. Named as ACT-Cpp-Packages

Code is named as in ACT-Cpp-Packages, the libraries it reuses: types in
`PascalCase`, functions and variables in `camelCase`, members prefixed
with `m_`, constants and enum values in `UPPER_CASE`. `cpp/.clang-tidy`
holds the full convention. Files are named in `snake_case`, `.hpp` and
`.cpp`.

Why: the code of the project and the code it reuses read the same.

Check: `scripts/lint-cpp.sh` for the identifiers; human review only for
the file names.

### CPP-3. Clean for clang-tidy

clang-tidy reports nothing on the code of `cpp/`, with `cpp/.clang-tidy`,
the configuration of ACT-Cpp-Packages. A check turned off for one line
(`NOLINT`) says why, next to it.

Why: the bugs a tool finds are not left to the review.

Check: `scripts/lint-cpp.sh`, on the code built by the presets `linux`
and `stm32f405`. TBD: on the code of `esp32c3`, whose compiler takes
flags that clang does not know; blocked by the first code of the Wi-Fi
module beyond its entry point.

### CPP-4. No compiler warning

The code of `cpp/` builds with `-Wall -Wextra -Werror`. The third-party
code keeps its own flags.

Why: a warning left once is never read again, and hides the next one.

Check: the build of every preset.

### CPP-5. No exception thrown

The code of `cpp/` throws no exception, and reports an error by what it
returns. On the laptop, a call to a third-party library that can throw is
wrapped in a `try` at the call, which turns the exception into a returned
error. On a board, the code builds with `-fno-exceptions`.

Why: an exception is a jump that the reader of the caller does not see,
and its unwinder costs the flash of a board.

Check: the build of every board preset, which rejects `throw` and `try`;
human review only on the laptop.

### CPP-6. No RTTI on a board

On a board, the code builds with `-fno-rtti`: no `dynamic_cast`, no
`typeid`.

Why: what needs the run-time type of an object is better served by an
interface, and the type information costs the flash of a board.

Check: the build of every board preset, which rejects them.

### CPP-7. No dynamic allocation on a board once started

The code that runs on a board allocates no memory once its start-up is
over, and at start-up only when it cannot be avoided
([technology](../../docs/architecture/technology.md#choices)).

Why: an allocation that fails, or a free handled badly, must not happen
while the drone flies.

Check: human review only.

### CPP-8. A target selects a container

A container, and each of its variants, is selected by a CMake target, and
by nothing else: no preset and no CMake option chooses one.

Why: every program of a node builds in one build, and what is built is
read in the list of the targets.

Check: human review only.

### CPP-9. A node folder builds and boots only

`cpp/node/<node>/` holds only what a program needs to build and to boot
on its node: toolchain settings, start-up, memory map, making the image.
Code that does something for the system, a driver included, lives in a
component.

Why: what a node imposes stays small, and the code of the system stays
where its tests reach it.

Check: human review only.

### CPP-10. No preprocessor condition on a node or a variant

No `#if` or `#ifdef` selects code by node or by variant. What differs
between two nodes or two variants is in separate source files, and the
target of each picks its own.

Why: the code that flies is the code that runs in simulation, read
without the noise of the conditions.

Check: human review only.

### CPP-11. A header is documented with Doxygen

Each type, function and constant declared in a header has a Doxygen
comment, `/** @brief ... */`, with its `@param` and its `@return` when it
has them, as in ACT-Cpp-Packages.

Why: the header is the interface of a piece of code, and its doc is read
where it is used, in the editor.

Check: human review only.
