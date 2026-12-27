"""Tests of the targets that scripts/build.sh builds, and of several builds started together.

CMake is a fake: nothing is built.
Run in the devcontainer: python3 -m unittest discover -s scripts/tests
"""

import os
import subprocess
import tempfile
import textwrap
import time
import unittest
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parents[1]

# It says when it starts and when it ends, for the build that calls it. A build lasts until the file
# `go` is there.
FAKE_CMAKE = textwrap.dedent(
    """\
    #!/bin/sh
    echo "$NAME starts" >> "$FAKE/events"
    [ "$1" != --build ] || printf '%s\\n' "$@" > "$FAKE/arguments"
    [ "$1" != --build ] || until [ -e "$FAKE/go" ]; do sleep 0.01; done
    echo "$NAME ends" >> "$FAKE/events"
    """
)
# What a build does alone: it configures, then builds.
ALONE = ["starts", "ends", "starts", "ends"]


class BuildTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name).resolve()
        (self.root / "cpp").mkdir()
        self.write("scripts/build.sh", (SCRIPTS / "build.sh").read_text())
        self.write("bin/cmake", FAKE_CMAKE)

    def write(self, name, text):
        path = self.root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
        path.chmod(0o755)

    def start(self, name, preset, *targets):
        path = f"{self.root}/bin:{os.environ['PATH']}"
        with open(self.root / f"{name}.log", "wb") as log:
            process = subprocess.Popen(
                [str(self.root / "scripts/build.sh"), preset, *targets],
                env=dict(os.environ, PATH=path, FAKE=str(self.root), NAME=name),
                stdout=log,
                stderr=log,
            )
        self.addCleanup(process.wait)
        self.addCleanup((self.root / "go").touch)  # first: it ends the build of a test that failed
        return process

    def events(self):
        path = self.root / "events"
        return path.read_text().splitlines() if path.exists() else []

    def wait_for(self, condition):
        deadline = time.monotonic() + 10
        while not condition():
            self.assertLess(time.monotonic(), deadline, self.events())
            time.sleep(0.01)

    def wait_for_events(self, count):
        self.wait_for(lambda: len(self.events()) >= count)

    def test_builds_the_targets_asked_in_one_build(self):
        (self.root / "go").touch()
        for targets in ((), ("one",), ("one", "two")):
            options = ["--target", *targets] if targets else []
            with self.subTest(targets):
                (self.root / "events").unlink(missing_ok=True)

                self.assertEqual(self.start("build", "linux", *targets).wait(20), 0)

                self.assertEqual(self.events(), [f"build {event}" for event in ALONE])
                arguments = (self.root / "arguments").read_text().splitlines()
                self.assertEqual(arguments, ["--build", "--preset", "linux", *options])

    def test_a_second_build_of_a_preset_waits_for_the_first(self):
        first = self.start("first", "linux")
        self.wait_for_events(3)  # it builds
        second = self.start("second", "linux")
        log = self.root / "second.log"
        self.wait_for(lambda: "waits for another build of linux" in log.read_text())
        (self.root / "go").touch()

        self.assertEqual((first.wait(20), second.wait(20)), (0, 0))
        self.assertEqual(
            self.events(), [f"{name} {event}" for name in ("first", "second") for event in ALONE]
        )

    def test_two_presets_build_at_once(self):
        first = self.start("first", "linux")
        self.wait_for_events(3)
        second = self.start("second", "stm32f405")
        self.wait_for_events(6)  # both build
        (self.root / "go").touch()

        self.assertEqual((first.wait(20), second.wait(20)), (0, 0))

    def test_a_build_that_was_killed_holds_nobody(self):
        first = self.start("first", "linux")
        self.wait_for_events(3)
        first.kill()
        first.wait()
        (self.root / "go").touch()  # its cmake ends

        self.assertEqual(self.start("second", "linux").wait(20), 0)


if __name__ == "__main__":
    unittest.main()
