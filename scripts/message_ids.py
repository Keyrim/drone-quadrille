"""Checks the registry of the message ids (cpp/config/message-ids.txt) against the .options files.

Usage: python3 -I scripts/message_ids.py <root>

Exits 1, naming each line at fault, when:
- a `msgid` of a .options file under <root>/cpp/ is not a `used` line of that message;
- an id, or a message, is twice in the registry;
- a `used` line has no `msgid` in a .options file.
"""

import re
import sys
from pathlib import Path

STATES = {"used", "retired", "reserved"}
MSGID = re.compile(r"^(?P<message>\S+)\s+msgid:(?P<id>\d+)\s*(?:#.*)?$")


def read_registry(path, errors):
    """Returns {id: (message, owner, state, line)} and reports the malformed or repeated lines."""
    entries = {}
    messages = {}
    for number, text in enumerate(path.read_text().splitlines(), 1):
        text = text.strip()
        if not text or text.startswith("#"):
            continue
        where = f"{path}:{number}"
        fields = text.split()
        if len(fields) != 4 or not fields[0].isdigit() or fields[3] not in STATES:
            errors.append(f"{where}: expected '<id> <package.Message> <owner> <used|retired|reserved>'")
            continue
        message_id, message, owner, state = int(fields[0]), fields[1], fields[2], fields[3]
        if message_id in entries:
            errors.append(f"{where}: the id {message_id} is already at line {entries[message_id][3]}")
            continue
        if message != "-" and message in messages:
            errors.append(f"{where}: the message {message} is already at line {messages[message]}")
            continue
        entries[message_id] = (message, owner, state, number)
        if message != "-":
            messages[message] = number
    return entries


def read_options(root):
    """Returns [(message, id, file, line)] of every `msgid` of the .options files under cpp/."""
    found = []
    for path in sorted((root / "cpp").rglob("*.options")):
        if "build" in path.relative_to(root / "cpp").parts[:-1]:
            continue
        for number, text in enumerate(path.read_text().splitlines(), 1):
            match = MSGID.match(text.strip())
            if match:
                found.append((match["message"], int(match["id"]), path, number))
    return found


def main():
    root = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else Path.cwd()
    registry_path = root / "cpp" / "config" / "message-ids.txt"
    errors = []
    if not registry_path.is_file():
        print(f"{registry_path}: no registry", file=sys.stderr)
        return 1
    entries = read_registry(registry_path, errors)

    by_message = {entry[0]: (message_id, entry) for message_id, entry in entries.items()}
    declared = set()
    for message, message_id, path, number in read_options(root):
        where = f"{path.relative_to(root)}:{number}"
        declared.add(message)
        known = by_message.get(message)
        if known is None:
            errors.append(f"{where}: {message} msgid:{message_id} is not in the registry")
        elif known[0] != message_id:
            errors.append(f"{where}: {message} has msgid:{message_id}, the registry gives it {known[0]}")
        elif known[1][2] != "used":
            errors.append(f"{where}: {message} msgid:{message_id} is {known[1][2]} in the registry, not used")

    for message_id, (message, _owner, state, number) in sorted(entries.items()):
        if state == "used" and message not in declared:
            errors.append(f"{registry_path.relative_to(root)}:{number}: {message_id} {message} is used, "
                          "but no .options gives it a msgid")

    for error in errors:
        print(error, file=sys.stderr)
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
