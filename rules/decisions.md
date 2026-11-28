# Decisions <!-- omit from toc -->

Read by: anyone who makes or revisits an architecture choice.
Changed: by explicit decision in conversation, after the owner's approval.

## Table of contents <!-- omit from toc -->

- [Concept](#concept)
- [Rules](#rules)
  - [DEC-1. What gets an ADR](#dec-1-what-gets-an-adr)
  - [DEC-2. ADR format](#dec-2-adr-format)
  - [DEC-3. An accepted ADR is never modified](#dec-3-an-accepted-adr-is-never-modified)
  - [DEC-4. Cite the ADR, do not copy it](#dec-4-cite-the-adr-do-not-copy-it)

## Concept

A decision that gets an ADR (architecture decision record, DEC-1) is
recorded when the choice is made, all along the project. Example: protobuf
rather than a hand-made binary format, schema evolution against code size.

## Rules

### DEC-1. What gets an ADR

Write an ADR for a choice that is hard to undo or that touches several
containers or components: a library, a protocol, a boundary. A small local
choice stays in the doc of the piece it concerns.

Why: an ADR for everything hides the decisions that matter.

Check: human review only.

### DEC-2. ADR format

One file per ADR, `NNNN-title.md`, with: title, status (proposed, accepted,
rejected, superseded by NNNN), date, context, options considered with a pro
and a con each, decision, consequences.

Why: the rejected options and the consequences are what a later reader needs.

Check: human review only.

### DEC-3. An accepted ADR is never modified

Going back on an accepted ADR means a new ADR that cites the old one; the old
one takes the status "superseded by NNNN".

Why: the history of the choices stays readable. ADRs are the only docs that
keep the past; the other docs describe the current design.

Check: human review only.

### DEC-4. Cite the ADR, do not copy it

A doc cites an ADR by its number instead of copying its why.

Why: two copies of a why drift ([R-2](global.md#r-2-one-fact-one-place)).

Check: human review only.
