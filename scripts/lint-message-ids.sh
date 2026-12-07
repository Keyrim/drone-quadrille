#!/usr/bin/env bash
# Checks the registry of the message ids, cpp/config/message-ids.txt, against the `msgid` of the
# .options files under cpp/ (docs/process/build.md). It fails when:
# - a `msgid` of a .options file is not a `used` line of that message in the registry;
# - an id, or a message, is twice in the registry;
# - a `used` line has no `msgid` in a .options file.
#
# Usage, from anywhere in the repository:
#   scripts/lint-message-ids.sh          check the repository
#   scripts/lint-message-ids.sh <root>   check the copy of the repository at <root>
set -euo pipefail

here="$(cd "$(dirname "$0")" && pwd)"
root="${1:-$here/..}"

exec python3 -I "$here/message_ids.py" "$root"
