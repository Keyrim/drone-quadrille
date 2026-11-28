# Documentation rules <!-- omit from toc -->

Read by: anyone writing or reviewing a doc.
Changed: by explicit decision in conversation, after the owner's approval.

## Table of contents <!-- omit from toc -->

- [Rules](#rules)
  - [DOC-1. Design, not progress](#doc-1-design-not-progress)
  - [DOC-2. Never cite the template](#doc-2-never-cite-the-template)
  - [DOC-3. Point to the files that hold the answer](#doc-3-point-to-the-files-that-hold-the-answer)
  - [DOC-4. Rules only in rule files](#doc-4-rules-only-in-rule-files)
  - [DOC-5. Where a contract lives](#doc-5-where-a-contract-lives)
  - [DOC-6. A decision lives where it has its impact](#doc-6-a-decision-lives-where-it-has-its-impact)
  - [DOC-7. An empty list is written "none"](#doc-7-an-empty-list-is-written-none)
  - [DOC-8. A project term is defined where it is introduced](#doc-8-a-project-term-is-defined-where-it-is-introduced)
  - [DOC-9. A risk on one component lives in its doc](#doc-9-a-risk-on-one-component-lives-in-its-doc)
  - [DOC-10. A value is written where it is used](#doc-10-a-value-is-written-where-it-is-used)

## Rules

### DOC-1. Design, not progress

A doc describes the system as designed. It carries no progress status. What
is not known yet is written `TBD`, with what blocks it. A shortcut taken on
purpose is design, not progress: it is written as debt, with what will
trigger its removal.

Why: a doc that mixes design and progress is wrong as soon as the work moves.

Check: human review only.

### DOC-2. Never cite the template

A project doc never cites the template it follows, neither a question nor its
identifier.

Why: the template is a proposal each project adapts; a project doc must be
read without it.

Check: human review only.

### DOC-3. Point to the files that hold the answer

When files hold the answer (code, build files, configuration, a datasheet), a
doc does not list or copy their content: it says where they are, and writes
only what they do not say (why, constraints, grouping).

Why: a copy drifts from its source
([R-2](global.md#r-2-one-fact-one-place)), and a long list hides what matters.

Check: human review only.

### DOC-4. Rules only in rule files

A rule is written in a rule file, never in a design doc: a rule true for any
project in the rules of the template, a convention of the project in the rules
of the project. A design constraint is written in prose in the design doc,
with what imposes it.

Why: a reader of a design doc wants the design first; rules read in a row are
easier to apply and to check.

Check: human review only.

### DOC-5. Where a contract lives

The contract of a link lives in the repository that owns both of its ends.
When the ends belong to different repositories, or one end is owned by
another team or bought, and no input document holds it, it lives in
`contracts/` of the doc repository. A
contract says whether it is transcribed from an existing product (as-built)
or agreed between its owners (agreed).

Why: a contract is changed by the owners of its two ends, and lives where
both can review it.

Check: human review only.

### DOC-6. A decision lives where it has its impact

A decision is written in the doc of the smallest piece whose code alone it
changes: a component, a container, or the system. The other docs cite it.
A link whose contract is decided by the components of its ends (the bus
between a daemon and its proxy) has its contract in the doc of those
components; the container doc names the link and says it is decided by its
components. A decision that also gets an ADR
([DEC-1](decisions.md#dec-1-what-gets-an-adr)) is cited there.

Why: a decision written above its impact ties together docs that could
change apart.

Check: human review only.

### DOC-7. An empty list is written "none"

A list a doc must hold is written even when it is empty, as "none".

Why: an empty list and a forgotten one look the same.

Check: human review only.

### DOC-8. A project term is defined where it is introduced

A term coined by the project is defined in the doc that introduces it. A
glossary that gathers every term is an index: it links to the definitions and
does not copy them.

Why: the term is born with the design that needs it, and changes with it.

Check: human review only.

### DOC-9. A risk on one component lives in its doc

A risk or a debt item that concerns one component is written in the doc of
that component, not in the risks doc of the system.

Why: whoever changes the component reads its doc, not the system's risks.

Check: human review only.

### DOC-10. A value is written where it is used

A numeric value is written in the doc of the piece that uses it. A doc
that gathers values is an index: it links to them and does not copy them.

Why: a value changes with the behaviour that needs it.

Check: human review only.
