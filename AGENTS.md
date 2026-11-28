# drone-again

## Always

Load `rules/global.md` at the start of every session.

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
