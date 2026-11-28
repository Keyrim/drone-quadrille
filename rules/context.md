# Context rules <!-- omit from toc -->

Read by: anyone writing or reviewing the Context or the Hardware doc of a
project.
Changed: by explicit decision in conversation, after the owner's approval.

## Table of contents <!-- omit from toc -->

- [Rules](#rules)
  - [CTX-1. An imposed fact is written in Context](#ctx-1-an-imposed-fact-is-written-in-context)
  - [CTX-2. Context names the hardware, Hardware describes it](#ctx-2-context-names-the-hardware-hardware-describes-it)
  - [CTX-3. Context holds what an actor would notice](#ctx-3-context-holds-what-an-actor-would-notice)

## Rules

### CTX-1. An imposed fact is written in Context

A fact imposed on a decided part of the design (a technology imposed by the
customer, a platform required by another team) is written in Context; the doc
of that part cites it.

Why: what is imposed must be told apart from what the project chose, and
read before the choices.

Check: human review only.

### CTX-2. Context names the hardware, Hardware describes it

Context only names a piece of hardware the software drives, even when it is
outside the system; the Hardware doc describes it.

Why: one description of each piece of hardware
([R-2](global.md#r-2-one-fact-one-place)).

Check: human review only.

### CTX-3. Context holds what an actor would notice

A statement belongs in Context only if an actor would notice that it was
done differently. Otherwise it is solution, and is written in the doc of
the decided part it concerns.

Why: a solution written in Context freezes a choice that nobody made.

Check: human review only.
