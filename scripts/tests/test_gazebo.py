"""Tests of what scripts/gazebo.sh builds, of the world it takes, and of how it starts Gazebo.

Gazebo, the build and what gets a world ready are fakes: nothing is built nor downloaded, and no
window opens.
Run in the devcontainer: python3 -m unittest discover -s scripts/tests
"""

import os
import subprocess
import tempfile
import textwrap
import unittest
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parents[1]
PLUGINS = "cpp/build/linux/lib/sim"
# One build for all: each one looks at the whole preset first, which takes seconds.
BUILD = "build linux quadrille-sim-plugin quadrille-sim-chase-camera quadrille-sim-sticks-panel"

# FAKE_BROKEN is the target that does not build.
FAKE_BUILD = textwrap.dedent(
    """\
    #!/bin/sh
    echo "build $*" >> "$FAKE/events"
    for target; do [ "$target" != "$FAKE_BROKEN" ] || exit 1; done
    """
)

FAKE_GZ = textwrap.dedent(
    """\
    #!/bin/sh
    echo "gz $*" >> "$FAKE/events"
    echo "$GZ_SIM_SYSTEM_PLUGIN_PATH" > "$FAKE/system-plugins"
    echo "${GZ_GUI_PLUGIN_PATH-none}" > "$FAKE/window-plugins"
    echo "$GZ_SIM_RESOURCE_PATH" > "$FAKE/models"
    """
)

# As the real one: the list without a world, an error for one that it does not have.
FAKE_WORLDS = textwrap.dedent(
    """\
    import os, sys

    if not sys.argv[1:]:
        print("the list")
        sys.exit()
    with open(os.environ["FAKE"] + "/events", "a") as events:
        print("world", *sys.argv[1:], file=events)
    if sys.argv[1] != "park":
        sys.exit(1)
    print("/a folder/world.sdf")
    print("/a folder:/models")
    """
)

# No Gazebo runs.
FAKE_PGREP = "#!/bin/sh\nexit 1\n"


class GazeboTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name).resolve()
        (self.root / PLUGINS).mkdir(parents=True)
        (self.root / "events").touch()
        self.write("scripts/gazebo.sh", (SCRIPTS / "gazebo.sh").read_text())
        self.write("scripts/gazebo_worlds.py", FAKE_WORLDS)
        self.write("scripts/build.sh", FAKE_BUILD)
        self.write("bin/gz", FAKE_GZ)
        self.write("bin/pgrep", FAKE_PGREP)

    def write(self, name, text):
        path = self.root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
        path.chmod(0o755)

    def start(self, *arguments, broken=""):
        """Runs gazebo.sh, keeps what it said; returns its status and what it did, in order."""
        env = dict(
            os.environ,
            PATH=f"{self.root}/bin:{os.environ['PATH']}",
            DISPLAY=":0",
            FAKE=str(self.root),
            FAKE_BROKEN=broken,
        )
        for name in ("GZ_SIM_SYSTEM_PLUGIN_PATH", "GZ_GUI_PLUGIN_PATH"):
            env.pop(name, None)
        script = [str(self.root / "scripts/gazebo.sh"), *arguments]
        ended = subprocess.run(script, env=env, capture_output=True, text=True, timeout=20)
        self.output, self.errors = ended.stdout, ended.stderr
        return ended.returncode, (self.root / "events").read_text().splitlines()

    def test_builds_every_plugin_before_its_window(self):
        status, events = self.start("--world", "park")

        self.assertEqual(status, 0)
        self.assertEqual(events, [BUILD, "world park", "gz sim -r /a folder/world.sdf"])
        self.assertEqual((self.root / "models").read_text().strip(), "/a folder:/models")
        for name in ("system-plugins", "window-plugins"):
            self.assertEqual((self.root / name).read_text().strip(), str(self.root / PLUGINS))

    def test_builds_no_plugin_of_the_window_without_it(self):
        for arguments in (("--world", "park", "--headless"), ("--headless", "--world", "park")):
            with self.subTest(arguments):
                (self.root / "events").write_text("")

                status, events = self.start(*arguments)

                self.assertEqual(status, 0)
                gazebo = "gz sim -r -s --headless-rendering /a folder/world.sdf"
                self.assertEqual(events, ["build linux quadrille-sim-plugin", "world park", gazebo])
                self.assertEqual((self.root / "window-plugins").read_text().strip(), "none")

    def test_prints_the_list_without_a_world(self):
        for arguments in ((), ("--headless",), ("--world",), ("--headless", "--world")):
            with self.subTest(arguments):
                status, events = self.start(*arguments)

                self.assertEqual((status, events), (0, []))
                self.assertRegex(self.output, r"^usage: .*\nthe list\n$")

    def test_refuses_what_is_not_in_its_usage(self):
        for arguments in (("park",), ("--world", "park", "--world", "park"), ("--headless",) * 2):
            with self.subTest(arguments):
                status, events = self.start(*arguments)

                self.assertEqual((status, events), (1, []))
                self.assertTrue(self.errors.startswith("usage: "))

    def test_does_not_start_without_the_world(self):
        status, events = self.start("--world", "nowhere")

        self.assertEqual(status, 1)
        self.assertEqual(events[-1], "world nowhere")

    def test_does_not_start_when_a_plugin_does_not_build(self):
        for target in ("plugin", "chase-camera", "sticks-panel"):
            with self.subTest(target):
                (self.root / "events").write_text("")

                status, events = self.start("--world", "park", broken=f"quadrille-sim-{target}")

                self.assertNotEqual(status, 0)
                self.assertEqual(events, [BUILD])


if __name__ == "__main__":
    unittest.main()
