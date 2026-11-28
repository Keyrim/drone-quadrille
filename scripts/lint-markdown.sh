#!/usr/bin/env bash
# Lints every Markdown file of the repository with markdownlint-cli2, as the CI does. The files
# and the rules are in .markdownlint-cli2.jsonc, at the root.
#
# Usage, in the devcontainer, from anywhere in the repository:
#   scripts/lint-markdown.sh          report the issues, exit non-zero if there is one
#   scripts/lint-markdown.sh --fix    also fix the ones markdownlint can fix
set -euo pipefail

cd "$(dirname "$0")/.."
exec markdownlint-cli2 "$@"
