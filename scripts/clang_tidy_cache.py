#!/usr/bin/env -S python3 -I
"""Runs clang-tidy on one source file, unless the same run was clean before: the cache of lint-cpp.sh.

Usage: as the clang-tidy of run-clang-tidy, `-clang-tidy-binary scripts/clang_tidy_cache.py`, with:
- CLANG_TIDY_CACHE_DIR: the folder of the cache;
- CLANG_TIDY_CACHE_BINARY: the clang-tidy to run;
- CLANG_TIDY_CACHE_SCAN_DEPS: the clang-scan-deps of the same LLVM;
- CLANG_TIDY_CACHE_LOG, optional: a file where each call on a source file appends a line,
  `hit <file>` when the cache answered, `run <file>` when clang-tidy ran.

A run is clean when clang-tidy exits 0 and prints no diagnostic. The cache keeps an empty file per
clean run, named by the hash of all that the run reads:
- the version of clang-tidy, and its arguments;
- the compile command of the file, with the extra arguments clang-tidy adds to it;
- the path and the content of every file the source includes, as clang-scan-deps finds them with
  that command: the system headers and the generated headers too, and the comments, so a NOLINT;
- every .clang-tidy and .clang-format in the folder of each of these files, or above it.
When the hash is in the cache, clang-tidy is not run: the call exits 0, as the clean run did. Any
other call runs clang-tidy as is, and is cached when it ends clean. A call with an argument the
cache does not know (-export-fixes, -list-checks, two files...) runs clang-tidy without the cache.

Tests: python3 -m unittest discover -s scripts/tests, in the devcontainer.
"""

import hashlib
import json
import os
import shlex
import subprocess
import sys
import tempfile
from pathlib import Path

# Changed when the key changes meaning: every entry made before is then missed.
KEY_FORMAT = "1"

# The arguments of clang-tidy that the cache knows, without their leading dashes. Each changes the
# key as it is written.
VALUE_OPTIONS = {
    "p",
    "extra-arg",
    "extra-arg-before",
    "checks",
    "config",
    "header-filter",
    "exclude-header-filter",
    "line-filter",
    "warnings-as-errors",
}
FLAG_OPTIONS = {"quiet", "use-color", "system-headers", "allow-no-checks"}

CONFIG_FILES = (".clang-tidy", ".clang-format")


class Call:
    """A call of clang-tidy on one source file, as the cache understands it."""

    def __init__(self, build, before, after, source):
        self.build = build
        self.before = before
        self.after = after
        self.source = source


def parse(args):
    """Returns the Call that args make, or None when the cache does not understand them."""
    build = None
    before = []
    after = []
    sources = []
    index = 0
    while index < len(args):
        arg = args[index]
        index += 1
        if not arg.startswith("-"):
            sources.append(arg)
            continue
        name, equal, value = arg.lstrip("-").partition("=")
        if name in FLAG_OPTIONS:
            continue
        if name not in VALUE_OPTIONS:
            return None
        if not equal:
            if index == len(args):
                return None
            value = args[index]
            index += 1
        if name == "p":
            build = value
        elif name == "extra-arg":
            after.append(value)
        elif name == "extra-arg-before":
            before.append(value)
    if build is None or len(sources) != 1:
        return None
    return Call(build, before, after, sources[0])


def compile_commands(call):
    """Returns the commands of the source in the compile database, as clang-tidy runs them."""
    database = json.loads((Path(call.build) / "compile_commands.json").read_text())
    source = Path(call.source).resolve()
    commands = []
    for entry in database:
        directory = entry["directory"]
        if (Path(directory) / entry["file"]).resolve() != source:
            continue
        arguments = entry.get("arguments") or shlex.split(entry["command"])
        # As clang-tidy adds them: -extra-arg-before after the compiler, -extra-arg at the end.
        arguments = arguments[:1] + call.before + arguments[1:] + call.after
        commands.append({"directory": directory, "file": entry["file"], "arguments": arguments})
    return commands


def make_dependencies(text):
    """Returns the files of a make rule, as clang-scan-deps writes them, without its target."""
    text = text.replace("\\\n", " ").replace("$$", "$")
    words = []
    word = ""
    escaped = False
    for char in text:
        if escaped:
            word += char
            escaped = False
        elif char == "\\":
            escaped = True
        elif char.isspace():
            if word:
                words.append(word)
            word = ""
        else:
            word += char
    if word:
        words.append(word)
    return [word for word in words if not word.endswith(":")]


def dependencies(scan_deps, command):
    """Returns every file the command reads, the source first. Raises ValueError when the scan fails."""
    with tempfile.TemporaryDirectory() as folder:
        database = Path(folder) / "compile_commands.json"
        database.write_text(json.dumps([command]))
        scan = subprocess.run(
            [scan_deps, "-compilation-database", str(database), "-format", "make"],
            capture_output=True,
            text=True,
            check=False,
        )
    if scan.returncode != 0:
        reason = scan.stderr.strip().splitlines()[:2]
        raise ValueError(f"clang-scan-deps failed: {' '.join(reason)}")
    directory = Path(command["directory"])
    return [directory / path for path in make_dependencies(scan.stdout)]


class Hasher:
    """The hashes of the files a call reads, each file read once."""

    def __init__(self):
        self.files = {}
        self.folders = {}

    def file(self, path):
        key = str(path)
        if key not in self.files:
            self.files[key] = hashlib.sha256(Path(path).read_bytes()).hexdigest()
        return self.files[key]

    def configs(self, folder):
        """Returns the configuration files in folder and above it."""
        key = str(folder)
        if key not in self.folders:
            found = [folder / name for name in CONFIG_FILES if (folder / name).is_file()]
            parent = folder.parent
            self.folders[key] = found + (self.configs(parent) if parent != folder else [])
        return self.folders[key]


def cache_key(call, args, binary, scan_deps):
    """Returns the hash of all that the run of clang-tidy reads, or None when it is not known."""
    commands = compile_commands(call)
    if not commands:
        return None
    version = subprocess.run([binary, "--version"], capture_output=True, text=True, check=True)
    digest = hashlib.sha256()

    def feed(*parts):
        for part in parts:
            digest.update(part.encode())
            digest.update(b"\0")

    feed(KEY_FORMAT, version.stdout, *args)
    hasher = Hasher()
    configs = set()
    for command in commands:
        feed(json.dumps(command))
        for path in dependencies(scan_deps, command):
            feed(str(path), hasher.file(path))
            # clang-tidy looks from the path as included; a link may lead elsewhere.
            configs.update(hasher.configs(Path(os.path.normpath(path)).parent))
            configs.update(hasher.configs(path.resolve().parent))
    for path in sorted(configs):
        feed(str(path), hasher.file(path))
    return digest.hexdigest()


def known_key(call, args, binary, scan_deps):
    """Returns cache_key, or None when a file it reads cannot be read: clang-tidy then runs."""
    try:
        return cache_key(call, args, binary, scan_deps)
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as error:
        print(f"clang_tidy_cache.py: no cache for {call.source}: {error}", file=sys.stderr)
        return None


def log(call, status):
    path = os.environ.get("CLANG_TIDY_CACHE_LOG")
    if path:
        with open(path, "a", encoding="utf-8") as file:
            file.write(f"{status} {call.source}\n")


def main(args):
    try:
        binary = os.environ["CLANG_TIDY_CACHE_BINARY"]
        cache = Path(os.environ["CLANG_TIDY_CACHE_DIR"])
        scan_deps = os.environ["CLANG_TIDY_CACHE_SCAN_DEPS"]
    except KeyError as missing:
        print(f"clang_tidy_cache.py: {missing} is not set", file=sys.stderr)
        return 2

    call = parse(args)
    if call is None:
        os.execvp(binary, [binary, *args])

    key = known_key(call, args, binary, scan_deps)
    entry = cache / key if key else None
    if entry is not None and entry.is_file():
        # Its date tells lint-cpp.sh that the entry is still used.
        entry.touch()
        log(call, "hit")
        print("clang_tidy_cache.py: clean before, with the same files: not run", file=sys.stderr)
        return 0

    run = subprocess.run([binary, *args], capture_output=True, check=False)
    sys.stdout.buffer.write(run.stdout)
    sys.stderr.buffer.write(run.stderr)
    log(call, "run")
    # A file changed while clang-tidy ran is not cached: the run may have read either version.
    if (
        entry is not None
        and run.returncode == 0
        and not run.stdout.strip()
        and known_key(call, args, binary, scan_deps) == key
    ):
        cache.mkdir(parents=True, exist_ok=True)
        entry.touch()
    return run.returncode


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
