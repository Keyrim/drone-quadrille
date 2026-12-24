"""Tells the programs of a build folder of cpp/, as CMake last configured it.

Usage:
  python3 -I scripts/cmake_programs.py <build folder>             list the programs
  python3 -I scripts/cmake_programs.py <build folder> <target>    print the path of a program

It reads the reply of the file API of CMake (cmake-file-api(7)) to the query codemodel-v2, never
the files of the build folder: those of a library that was renamed or moved stay there, under the
same names. A target that is not a program, or whose program is not built, is an error.
"""

import json
import sys
from pathlib import Path


def read_targets(build):
    """Returns {name: target} of the last reply of CMake in a build folder."""
    reply = build / ".cmake/api/v1/reply"
    index = max(reply.glob("index-*.json"), default=None)
    if index is None:
        sys.exit(f"ERROR: no reply of the file API of CMake in {build}")
    codemodel = json.loads(index.read_text())["reply"]["codemodel-v2"]["jsonFile"]
    entries = json.loads((reply / codemodel).read_text())["configurations"][0]["targets"]
    return {entry["name"]: json.loads((reply / entry["jsonFile"]).read_text()) for entry in entries}


def program_path(build, target):
    """Returns where the build makes the program of a target, None when it is not a program."""
    if target["type"] == "EXECUTABLE":
        return build / target["artifacts"][0]["path"]
    # The board check of the Wi-Fi module: a build of its own, in the folder that
    # cpp/CMakeLists.txt gives it, which CMake does not tell here.
    if target["name"].endswith("-board-check"):
        return build / "board-check" / f"{target['name']}.elf"
    return None


def main():
    if len(sys.argv) not in (2, 3):
        sys.exit("usage: cmake_programs.py <build folder> [<target>]")
    build = Path(sys.argv[1])
    paths = {name: program_path(build, target) for name, target in read_targets(build).items()}
    programs = {name: path for name, path in paths.items() if path}
    if len(sys.argv) == 2:
        print(*programs, sep="\n")
        return
    name = sys.argv[2]
    if name not in programs:
        sys.exit(f"ERROR: {name} is not a program of {build}")
    if not programs[name].is_file():
        sys.exit(f"ERROR: the build made no {programs[name]}")
    print(programs[name])


if __name__ == "__main__":
    main()
