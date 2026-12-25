"""Tests of when scripts/fly.sh starts the simulated drone, and of how it ends.

Gazebo, its tools and the simulated drone are fakes: nothing flies.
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
PROGRAM = "cpp/build/linux/app/flight-controller/sim/flight-controller-sim"

# What gz answers to fly.sh before it starts the program.
FAKE_GZ = textwrap.dedent(
    """\
    #!/bin/sh
    case "$*" in
        "service -i -s /world/flight/set_pose") echo "  tcp://192.0.2.1:42289, gz.msgs.Pose, gz.msgs.Boolean" ;;
        *) exit 1 ;;
    esac
    """
)

# The process of the test stands for Gazebo, as it lives as long as the script.
FAKE_PGREP = textwrap.dedent(
    """\
    #!/bin/sh
    [ -n "$FAKE_GAZEBO" ] && echo "$FAKE_GAZEBO"
    """
)

FAKE_PROGRAM = textwrap.dedent(
    """\
    #!/bin/sh
    touch "$FAKE_STARTED"
    exec sleep 60
    """
)

# As flight-controller-sim does beside a program that has the drone.
REFUSED_PROGRAM = textwrap.dedent(
    """\
    #!/bin/sh
    echo "flight-controller-sim: another program has this drone: stop it first" >&2
    exit 1
    """
)


class FlyTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name).resolve()
        self.started = self.root / "started"
        self.write("scripts/fly.sh", (SCRIPTS / "fly.sh").read_text())
        self.write(PROGRAM, FAKE_PROGRAM)
        self.write("bin/gz", FAKE_GZ)
        self.write("bin/pgrep", FAKE_PGREP)

    def write(self, name, text):
        path = self.root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
        path.chmod(0o755)

    def fly(self, gazebo=str(os.getpid())):
        """Runs fly.sh until its program starts or it ends, then ends its input, which ends it."""
        env = dict(
            os.environ,
            PATH=f"{self.root}/bin:{os.environ['PATH']}",
            FAKE_GAZEBO=gazebo,
            FAKE_STARTED=str(self.started),
        )
        with subprocess.Popen(
            [str(self.root / "scripts/fly.sh")],
            env=env,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        ) as process:
            deadline = time.monotonic() + 20
            while process.poll() is None and not self.started.exists() and time.monotonic() < deadline:
                time.sleep(0.01)
            _, errors = process.communicate(timeout=20)
        return process.returncode, errors

    def test_starts_when_gazebo_runs(self):
        status, errors = self.fly()
        self.assertEqual(status, 0, errors)
        self.assertTrue(self.started.exists())

    def test_refuses_without_gazebo(self):
        status, errors = self.fly(gazebo="")
        self.assertEqual(status, 1)
        self.assertIn("ERROR: no Gazebo runs the world of the drone", errors)
        self.assertFalse(self.started.exists())

    def test_ends_with_a_program_that_gazebo_refuses(self):
        self.write(PROGRAM, REFUSED_PROGRAM)
        status, errors = self.fly()
        self.assertEqual(status, 1)
        self.assertIn("another program has this drone", errors)
        self.assertIn("fly.sh: flight-controller-sim ended by itself, status 1", errors)


if __name__ == "__main__":
    unittest.main()
