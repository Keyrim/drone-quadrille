# Markdown rules <!-- omit from toc -->

Read by: anyone creating or rewriting a Markdown doc.
Changed: by explicit decision in conversation, after the owner's approval.

## Table of contents <!-- omit from toc -->

- [Rules](#rules)
  - [MD-1. Table of contents](#md-1-table-of-contents)
  - [MD-2. Title out of the table of contents](#md-2-title-out-of-the-table-of-contents)
  - [MD-3. Header block](#md-3-header-block)

## Rules

### MD-1. Table of contents

Every doc has a `## Table of contents <!-- omit from toc -->` section
right after its header block (MD-3).

Why: docs are navigated, not read top to bottom.

Check: human review only.

### MD-2. Title out of the table of contents

The main title ends with `<!-- omit from toc -->` so the table of
contents leaves it out.

Why: the marker understood by Markdown All in One, which generates the
table of contents.

Check: human review only.

### MD-3. Header block

Every doc starts, right below its title, with a header block: `Read by:`
who reads it and when, `Changed:` when it changes and who approves.
Other lines (`Level:`, `Forbidden here:`) may follow.

Why: a doc nobody loads at the right moment rots.

Check: human review only.
