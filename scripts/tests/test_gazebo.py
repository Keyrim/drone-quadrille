"""Tests of what scripts/gazebo.sh builds, and of how it starts Gazebo.

Gazebo and the build are fakes: nothing is built, and no window opens.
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
WORLDS = "cpp/lib/sim/gazebo"

# As the real one, it builds one target and says nothing of an argument after it. FAKE_BROKEN is the
# target that does not build.
FAKE_BUILD = textwrap.dedent(
    """\
    #!/bin/sh
    echo "build $1 $2" >> "$FAKE/events"
    [ "$2" != "$FAKE_BROKEN" ]
    """
)

FAKE_GZ = textwrap.dedent(
    """\
    #!/bin/sh
    echo "gz $*" >> "$FAKE/events"
    echo "$GZ_SIM_SYSTEM_PLUGIN_PATH" > "$FAKE/system-plugins"
    echo "${GZ_GUI_PLUGIN_PATH-none}" > "$FAKE/window-plugins"
    """
)

# No Gazebo runs.
FAKE_PGREP = "#!/bin/sh\nexit 1\n"


class GazeboTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name).resolve()
        for name in (PLUGINS, WORLDS):
            (self.root / name).mkdir(parents=True)
        self.write("scripts/gazebo.sh", (SCRIPTS / "gazebo.sh").read_text())
        self.write("scripts/build.sh", FAKE_BUILD)
        self.write("bin/gz", FAKE_GZ)
        self.write("bin/pgrep", FAKE_PGREP)

    def write(self, name, text):
        path = self.root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
        path.chmod(0o755)

    def start(self, *arguments, broken=""):
        """Runs gazebo.sh; returns its status and what it did, in order."""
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
        status = subprocess.run(script, env=env, capture_output=True, timeout=20).returncode
        return status, (self.root / "events").read_text().splitlines()

    def test_builds_every_plugin_before_its_window(self):
        status, events = self.start()

        self.assertEqual(status, 0)
        self.assertCountEqual(
            events[:-1],
            [
                "build linux quadrille-sim-plugin",
                "build linux quadrille-sim-chase-camera",
                "build linux quadrille-sim-sticks-panel",
            ],
        )
        self.assertEqual(events[-1], f"gz sim -r {self.root / WORLDS}/flight.sdf")
        for name in ("system-plugins", "window-plugins"):
            self.assertEqual((self.root / name).read_text().strip(), str(self.root / PLUGINS))

    def test_builds_no_plugin_of_the_window_without_it(self):
        status, events = self.start("--headless")

        self.assertEqual(status, 0)
        world = f"{self.root / WORLDS}/flight.sdf"
        self.assertEqual(
            events, ["build linux quadrille-sim-plugin", f"gz sim -r -s --headless-rendering {world}"]
        )
        self.assertEqual((self.root / "window-plugins").read_text().strip(), "none")

    def test_does_not_start_when_a_plugin_does_not_build(self):
        for target in ("plugin", "chase-camera", "sticks-panel"):
            with self.subTest(target):
                (self.root / "events").unlink(missing_ok=True)

                status, events = self.start(broken=f"quadrille-sim-{target}")

                self.assertNotEqual(status, 0)
                self.assertEqual(events[-1], f"build linux quadrille-sim-{target}")


if __name__ == "__main__":
    unittest.main()
