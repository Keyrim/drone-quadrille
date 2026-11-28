# ADR-0002: FreeRTOS on the flight controller board <!-- omit from toc -->

Read by: anyone who adds a thread or an interrupt to the C++ code.
Changed: never once accepted; a new ADR supersedes it.

Status: accepted
Date: 2026-11-28

## Table of contents <!-- omit from toc -->

- [Context](#context)
- [Options considered](#options-considered)
- [Decision](#decision)
- [Consequences](#consequences)

## Context

The high layers of the C++ code are event-driven: a piece of software
reacts to the events it receives. The same sources run on the flight
controller board and on a PC. The Wi-Fi module already runs FreeRTOS,
brought by ESP-IDF, and the PC runs Linux.

## Options considered

- **Bare metal: one main loop and the interrupts.** Pro: nothing to port
  nor to configure. Con: no thread and no queue, so an event-driven piece
  is scheduled by hand, and differently from the PC.
- **FreeRTOS.** Pro: threads, queues and active objects, which keep
  event-driven code clean, on the board as on the Wi-Fi module and on the
  PC. Con: an RTOS to configure, and data shared between threads to
  protect.

## Decision

FreeRTOS on the flight controller board. In the high layers, a piece of
software that needs a thread has its own, fed by a queue, as an active
object. The low layers have no thread: they run in the interrupts of their
peripherals and in the context of their callers.

## Consequences

- What differs between Linux and FreeRTOS (threads, queues) is held by the
  low layers, with one implementation per OS.
- The code of a low layer can be called from any thread.
