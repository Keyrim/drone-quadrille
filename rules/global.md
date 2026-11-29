# Global rules <!-- omit from toc -->

Read by: everyone, every session.
Changed: by explicit decision in conversation, after the owner's approval.

## Table of contents <!-- omit from toc -->

- [Rules](#rules)
  - [R-1. English everywhere](#r-1-english-everywhere)
  - [R-2. One fact, one place](#r-2-one-fact-one-place)
  - [R-3. Document what is used, not who uses](#r-3-document-what-is-used-not-who-uses)
  - [R-4. Rule format](#r-4-rule-format)
  - [R-5. Identifiers are never deleted](#r-5-identifiers-are-never-deleted)
  - [R-6. A rule never cites its exceptions](#r-6-a-rule-never-cites-its-exceptions)

## Rules

### R-1. English everywhere

Everything written in this repository is in English: docs, code,
comments, commit messages, ADRs.

Why: one language, readable by everyone and by the tools.

Check: human review only.

### R-2. One fact, one place

A fact is written in one place; elsewhere, link to it. Do not copy into
a doc what the code already says: a header is the interface
([DOC-3](documentation.md#doc-3-point-to-the-files-that-hold-the-answer)).

Why: two copies drift, and nobody knows which one is true.

Check: human review only.

### R-3. Document what is used, not who uses

The doc of a piece documents what the piece uses and how, never who uses
it. Applies to Doxygen and code comments too. A doc that describes several
pieces (a diagram, an index, a list of links) names them all.

Why: adding a user to a piece does not change its doc.

Check: human review only.

### R-4. Rule format

A rule is a `### <ID>. <short title>` heading, the ID numbered with its
file's prefix (`R-1`, `MD-2`...). Its body is short, imperative,
checkable, followed by its why in one line and its check: the tool, or
"human review only". When the why is not known, it is written `Why: TBD`,
never invented. Rules are only in rule files
([DOC-4](documentation.md#doc-4-rules-only-in-rule-files)).

Why: a rule lost in prose is neither found, nor cited, nor checked.

Check: human review only.

### R-5. Identifiers are never deleted

A committed numbered item, whatever its kind, is never deleted nor
renumbered, and its title is not changed without reason. To retire it,
replace its text with `Removed: <reason>.` and keep its identifier.

Why: identifiers are cited elsewhere and must never point to another
item or to nothing.

Check: human review only.

### R-6. A rule never cites its exceptions

A rule states what holds, never the pieces that do not follow it. A piece
that does not follow a rule says so in its own doc, with the ID of the rule
and why.

Why: a rule that lists its exceptions grows with every piece, and the
reader of a piece does not see what it does not follow.

Check: human review only.
