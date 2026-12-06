# ADR-0004: A stream of `diag` as the logger of `cpp/` <!-- omit from toc -->

Read by: anyone who logs from a component, or who changes how a log is
written.
Changed: never once accepted; a new ADR supersedes it.

Status: proposed
Date: 2026-12-06

## Table of contents <!-- omit from toc -->

- [Context](#context)
- [Options considered](#options-considered)
- [Decision](#decision)
- [Consequences](#consequences)

## Context

Every component of `cpp/` logs the failures it detects
([CPP-18](../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected)),
through one interface, the same on the laptop, the flight controller
board and the Wi-Fi module. On a board, a log allocates nothing once
started
([CPP-7](../../rules/coding-rules/cpp.md#cpp-7-no-dynamic-allocation-on-a-board-once-started)),
and a log below the minimum level compiled leaves neither its call nor
its text in the flash. clang-tidy, with the configuration of
ACT-Cpp-Packages, reports function-like macros and C variadic calls.

Measured on the flight controller board, with the flags of its preset
(GCC 14, newlib-nano, `-Og`): `std::format_to_n` does not link, as it
pulls the wide-char `strftime` that newlib-nano lacks; `snprintf` with
`%f` costs 22 KB, and newlib allocates to write a float; `std::to_chars`
of a `float` costs 130 KB.

## Options considered

- **`AbsLogger` of ACT-Cpp-Packages, with `act_logger`.** Pro: the logger
  of the libraries reused, already written. Con: a log builds a
  `std::string` through a `std::ostringstream`, and `act_logger` holds
  `shared_ptr`, `map` and `vector`: each log allocates.
- **`std::format`.** Pro: standard, typed, the format checked at compile
  time. Con: does not link on the board.
- **The `snprintf` of newlib.** Pro: standard, familiar. Con: allocates
  to write a float, and costs 22 KB; a C variadic call.
- **printf, through a small library that does not allocate.** Pro:
  familiar, every float format. Con: stripping a log at compile time while
  GCC still checks its format needs a macro; a `NOLINT` on each macro and
  on the variadic call; one more dependency.
- **`{}` placeholders, with a formatter of our own.** Pro: reads as
  `std::format`, typed. Con: the format parsed, and its count of `{}`
  checked at compile time, by code of our own.
- **A stream, as `LoggerStream` of ACT-Cpp-Packages, into a buffer of
  fixed size.** Pro: the style of ACT-Cpp-Packages; clean for clang-tidy
  as is; no dependency; below the minimum compiled, a stream that does
  nothing, which the compiler removes with its text, with no macro. Con:
  the numbers formatted by code of our own, the floats with a fixed count
  of decimals.

## Decision

A stream: `m_log.warning() << "read failed: " << code;`, built by
[diag](../architecture/components/diag.md) in a buffer of fixed size on
the stack of the caller, and written to the link of the node in one
call. The levels are those of ACT-Cpp-Packages,
`act::foundation::LogsLevel`.

## Consequences

- No macro and no allocation; the same code on every node.
- A float is written with three decimals; a value with no `operator<<`
  does not compile, and an enum is written as its integer.
- An argument that calls a function is evaluated even when its log is
  stripped at compile time.
- `act_logger` is not used, on the laptop either: one interface for all
  of `cpp/`.
