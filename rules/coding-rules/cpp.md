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
  - [CPP-12. A namespace per library, not per folder](#cpp-12-a-namespace-per-library-not-per-folder)
  - [CPP-13. Free functions are grouped in a namespace](#cpp-13-free-functions-are-grouped-in-a-namespace)
  - [CPP-14. A dependency is injected by reference](#cpp-14-a-dependency-is-injected-by-reference)
  - [CPP-15. A failure is returned as an enum starting at OK](#cpp-15-a-failure-is-returned-as-an-enum-starting-at-ok)
  - [CPP-16. An interface holds no state](#cpp-16-an-interface-holds-no-state)
  - [CPP-17. One class per file](#cpp-17-one-class-per-file)
  - [CPP-18. A failure is logged where it is detected](#cpp-18-a-failure-is-logged-where-it-is-detected)
  - [CPP-19. One manager per component](#cpp-19-one-manager-per-component)
  - [CPP-20. Unit tests with GoogleTest](#cpp-20-unit-tests-with-googletest)
  - [CPP-21. A program starts its managers in order](#cpp-21-a-program-starts-its-managers-in-order)
  - [CPP-22. The logical time is never compared by hand](#cpp-22-the-logical-time-is-never-compared-by-hand)
  - [CPP-23. A fixed bug gets its test](#cpp-23-a-fixed-bug-gets-its-test)

These rules cover the C++ and the CMake of `cpp/`.

## Layout

```text
cpp/
  CMakeLists.txt, CMakePresets.json   the build (docs/process/build.md)
  .clang-format, .clang-tidy          links to those of libs/ACT-Cpp-Packages
  cmake/                              the toolchain files
  config/                             the configuration of the project (docs/process/build.md)
  node/<node>/                        what a program needs to build and boot on a node
  app/<container>/                    the program of a container with no variant
  app/<container>/<variant>/          the program of each variant of a container
  check/<node>/                       the board check of a node that runs the checks of every library
  lib/<library>/                      a library, the code that the programs share
```

A library splits its public headers from the rest:

```text
lib/<library>/
  CMakeLists.txt
  include/<library>/   the public headers, included as "<library>/<file>.hpp"
    constants/         the compile-time constants, grouped by topic
    models/            the data and value types
    services/          the classes that do something
    types/             the enums and the small plain types
    utilities/         the free functions (CPP-13)
  src/                 the sources and the private headers, in the same folders
  tests/               the unit tests, test_<subject>.cpp (CPP-20)
```

The code of a library for one node or one variant only is in a folder
named after it (`linux`, `stm32f405`, `esp32c3`...), in
`include/<library>/`, in `src/` and, for its checks on that node, in
`tests/` (CPP-10).

A library leaves out the folders it does not need. TBD: how the
libraries map to the physical components; blocked by the physical
components.

## Rules

### CPP-1. Formatted by clang-format

Every C++ file is formatted by clang-format, with `cpp/.clang-format`, the
configuration of ACT-Cpp-Packages. A region left unformatted
(`// clang-format off`) says why, next to it.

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
(`NOLINT`) says why, next to it. A check turned off or set for a folder is
in a `.clang-tidy` of that folder, which inherits `cpp/.clang-tidy` and
says why, next to it.

Why: the bugs a tool finds are not left to the review.

Check: `scripts/lint-cpp.sh`, on the code built by the presets `linux`
and `stm32f405`. TBD: on the code of `esp32c3`, whose compiler takes
flags that clang does not know; blocked by a compile database of
`esp32c3` that clang can read.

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
has them, as in ACT-Cpp-Packages. A value of an enum and a member of a
struct are documented by a trailing `///<`. A comment describes the code
it sits on: one copied from a similar function is rewritten for its new
place.

Why: the header is the interface of a piece of code, and its doc is read
where it is used, in the editor.

Check: human review only.

### CPP-12. A namespace per library, not per folder

The code of `cpp/` is in the namespace `quadrille`, and the code of a
library of `cpp/` in `quadrille::<library>`, as ACT-Cpp-Packages does with
`act::<library>`. A namespace never mirrors the folders: deeper, only
`detail`, for what a header must expose without it being its interface,
and a namespace that separates two names that would collide.

Why: a namespace prevents collisions; a deep one lengthens every name and
changes each time a file moves.

Check: human review only.

### CPP-13. Free functions are grouped in a namespace

Functions that share no state are free functions, grouped in a namespace,
never static methods of a class made for that purpose.

Why: a class used as a namespace can be instantiated, cannot be extended
by another file, and hides its functions from argument-dependent lookup.

Check: human review only.

### CPP-14. A dependency is injected by reference

A class receives what it uses without owning it as a reference, given to
its constructor and held as a reference. What it owns is a member, held by
value, or by `std::unique_ptr` when its type is chosen at run time. No
`new` and no `delete` are written by hand.

Why: who owns an object, and so who ends its life, is read in the types.

Check: human review only.

### CPP-15. A failure is returned as an enum starting at OK

A function whose signature is chosen in `cpp/`, that does something and
can fail, returns an enum, declared
with its class, whose first value is `OK` and the others the reasons it
fails. A function that also produces a value chooses how: a model that
holds the enum and the value, or a reference parameter. A function that
returns a failure is `[[nodiscard]]`. `bool` is returned only by a function that
answers a question (`isReady()`), never by one that does something.
`std::optional` says that a value may be absent, not that an operation
failed.

Why: with no exception (CPP-5), a failure is only seen if it is returned,
only handled if the caller cannot ignore it, and only understood if it
has a name; an enum at `OK` is valid once zero-initialised.

Check: human review only.

### CPP-16. An interface holds no state

An interface is an abstract class with only pure virtual methods and no
data member. Its destructor is public and virtual, or protected and
non-virtual when no object is destroyed through it. A class implements as
many interfaces as it needs, and inherits from at most one class that is
not an interface.

Why: several interfaces compose without conflict only when none carries
state, and a diamond of classes with state duplicates it.

Check: `scripts/lint-cpp.sh` for the destructor; human review only for
the rest.

### CPP-17. One class per file

A header declares one public class, and the file is named after it
(`FlightMode` in `flight_mode.hpp`). A small type that only serves this
class, such as its failure enum (CPP-15), may stay in its header.

Why: a class is found by its file name, and a change to one class
touches one file.

Check: human review only.

### CPP-18. A failure is logged where it is detected

The function that detects a failure logs its reason before returning it
(CPP-15). A caller that only passes the failure on does not log it
again. The logger is [diag](../../docs/architecture/components/diag.md).

Why: the reason of a failure is known only where it happens, and logged
once it is not read twice.

Check: human review only.

### CPP-19. One manager per component

A component has one manager, a class that inherits
`act::foundation::AbsManager`, and the rest of the system uses the
component through it only. A manager too large for one class delegates to
services it owns, which inherit `act::foundation::AbsService`. When its
`init()` returns `true`, the manager can be used; when it returns `false`,
it cannot: its reference is given to no other manager, and the manager
that calls this `init()` stops its own and returns `false` in turn.

Why: a component has one entry point, built as in ACT-Cpp-Packages, and a
manager that failed its start-up is never used.

Check: human review only.

### CPP-20. Unit tests with GoogleTest

The unit tests of a library are written with GoogleTest, in
`lib/<library>/tests/`, one `test_<subject>.cpp` file per subject. They
make one test program per library, `<library>-tests`, built and run on
the laptop only.

Why: the framework of ACT-Cpp-Packages, whose tests read the same; the
laptop runs them in the CI.

Check: the CI, which runs `ctest --preset linux`.

### CPP-21. A program starts its managers in order

The program of a container makes its managers, and what it gives each of
them, in the order of their dependencies. It calls the `init()` of a
manager before it gives the manager's reference to the next one, and stops
at the first that fails (CPP-19).

Why: a manager is used only once it is ready, and what a program starts is
read in one place, in the order it starts.

Check: human review only.

### CPP-22. The logical time is never compared by hand

A duration on the logical clock is waited for with a timer of `act_timer`
on `clocks.logical`, never computed from times read on that clock.

Why: the logical clock has no fixed origin: in simulation, it is the time
of Gazebo, which a drone can find far from zero when it starts.

Check: human review only.

### CPP-23. A fixed bug gets its test

A fix comes with a unit test, or a board check, that fails without the fix
and passes with it.

Why: a bug that was fixed once does not come back unseen.

Check: human review only.
