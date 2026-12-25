# quadrille

## Always

Load `rules/global.md` at the start of every session.

Ask the owner short, simple questions: one idea each, in plain words,
several rather than one long one.

Keep nothing in the memory of the assistant, such as the auto memory of
Claude Code: what the next sessions need is in the repository. To keep a
fact, propose it to the owner; when it is relevant, decide together where
it goes in the repository.

Write the specs and plans of superpowers in `.superpowers/specs/` and
`.superpowers/plans/`, never in `docs/`: they stay local and are not
committed.

## By task

Load what the task needs, on top of `rules/global.md`:

| Task                                       | Load                                                                                                                                         |
| ------------------------------------------ | -------------------------------------------------------------------------------------------------------------------------------------------- |
| Documentation                              | `rules/`, `rules/coding-rules/markdown.md`, and [Documentation work](#documentation-work).                                                   |
| Code of a component or a program           | `rules/contributing.md`, the coding rules of each language touched, `docs/process/setup.md`, the doc of each component touched and its ADRs. |
| Build, toolchain, devcontainer, CI         | `rules/contributing.md`, `docs/process/build.md`, `docs/process/setup.md`, `.devcontainer/README.md`.                                        |
| Flash, debug or wire a board               | `docs/hardware/hardware.md`, `docs/process/setup.md`.                                                                                        |
| Analysis of the flights played from a file | `docs/process/sequences.md`, the docs of `flight`, `attitude`, `sim` and `telemetry`.                                                        |

The doc of a component is in `docs/architecture/components/`; the
components and what they pass are in
`docs/architecture/logical-components.md`.

## Code work

1. Read the doc of the component before its code. When the change does
   not fit the design written there, ask the owner before changing it.
2. Write the code and its unit tests.
3. Before handing back: build every preset the change touches, run the
   unit tests and every lint script, with the commands of
   `docs/process/setup.md`. Report what could not run, a board that is not
   plugged in for instance.
4. A change to the design updates the doc of the piece in the same branch.

## Documentation work

Load `rules/` and `rules/coding-rules/markdown.md`.

The docs are written box by box, in the order of the graph of the doc
template. A box is started only when the owner asks for it, and is not
drafted ahead.

When a box starts:

1. Read its questions in the template, and what `old/` says about it.
2. Write a draft of the box.
3. Report to the owner what the draft leaves open: the questions with no
   answer, the contradictions found, and what comes from you rather than
   from `old/` or from the owner.
4. Apply what the owner decides.

Two local folders are not committed:

- `doc-rules/` holds the doc template. Load
  `doc-rules/software-doc-template.md` when it is there.
- `old/` is the previous documentation. No doc cites it.
