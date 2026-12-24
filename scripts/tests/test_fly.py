"""Tests of when scripts/fly.sh starts the simulated drone, and when it refuses.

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

SUBSCRIBERS = "Subscribers [Address, Message Type]:\n  tcp://192.0.2.1:42289, gz.msgs.Actuators\n"
NOBODY = "No publishers on topic [/quad/command/motor_speed]\n" + SUBSCRIBERS
SOMEBODY = "Publishers [Address, Message Type]:\n  tcp://192.0.2.1:34049, gz.msgs.Actuators\n" + SUBSCRIBERS

# What gz answers to fly.sh before it starts the program.
FAKE_GZ = textwrap.dedent(
    """\
    #!/bin/sh
    case "$*" in
        "service -i -s /world/flight/set_pose") echo "  tcp://192.0.2.1:42289, gz.msgs.Pose, gz.msgs.Boolean" ;;
        "topic -i -t /quad/command/motor_speed") printf '%s' "$FAKE_TOPIC" ;;
        *) exit 1 ;;
    esac
    """
)

# The process of the test stands for Gazebo, as it lives as long as the script.
FAKE_PGREP = textwrap.dedent(
    """\
    #!/bin/sh
    case "$*" in
        *gz-sim-*) echo "$FAKE_GAZEBO" ;;
        *) [ -n "$FAKE_OTHER" ] && echo "$FAKE_OTHER" ;;
    esac
    """
)

FAKE_PROGRAM = textwrap.dedent(
    """\
    #!/bin/sh
    touch "$FAKE_STARTED"
    exec sleep 60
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

    def fly(self, topic, other=""):
        """Runs fly.sh until its program starts or it ends, then ends its input, which ends it."""
        env = dict(
            os.environ,
            PATH=f"{self.root}/bin:{os.environ['PATH']}",
            FAKE_TOPIC=topic,
            FAKE_GAZEBO=str(os.getpid()),
            FAKE_OTHER=other,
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

    def test_starts_when_nothing_commands_the_motors(self):
        status, errors = self.fly(NOBODY)
        self.assertEqual(status, 0, errors)
        self.assertTrue(self.started.exists())

    def test_refuses_beside_a_program_that_commands_the_motors(self):
        status, errors = self.fly(SOMEBODY, other="4242 build/flight-controller-sim")
        self.assertEqual(status, 1)
        self.assertIn("ERROR: another program commands the motors of the drone", errors)
        self.assertIn("4242 build/flight-controller-sim", errors)
        self.assertFalse(self.started.exists())

    def test_refuses_beside_a_program_that_it_cannot_name(self):
        status, errors = self.fly(SOMEBODY)
        self.assertEqual(status, 1)
        self.assertIn("ERROR: another program commands the motors of the drone", errors)
        self.assertFalse(self.started.exists())

    def test_refuses_when_gazebo_does_not_tell(self):
        status, errors = self.fly("")
        self.assertEqual(status, 1)
        self.assertIn("ERROR: Gazebo did not tell", errors)
        self.assertFalse(self.started.exists())


if __name__ == "__main__":
    unittest.main()
