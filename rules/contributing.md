# Contributing rules <!-- omit from toc -->

Read by: anyone who commits to the repository.
Changed: by explicit decision in conversation, after the owner's approval.

## Table of contents <!-- omit from toc -->

- [Rules](#rules)
  - [CONTRIB-1. Conventional Commits](#contrib-1-conventional-commits)
  - [CONTRIB-2. Lint before pushing](#contrib-2-lint-before-pushing)

## Rules

### CONTRIB-1. Conventional Commits

A commit message follows
[Conventional Commits 1.0.0](https://www.conventionalcommits.org/en/v1.0.0/).

Why: commit messages stay homogeneous, in a convention the owner already
follows.

Check: human review only.

### CONTRIB-2. Lint before pushing

Before a push, every lint script, `scripts/lint-*.sh`, passes in the
devcontainer.

Why: the CI runs the same scripts; an issue found locally costs no CI
round trip.

Check: the CI, which runs each lint script.
