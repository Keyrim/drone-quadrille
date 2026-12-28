"""Tests of how scripts/gazebo_worlds.py lists the worlds, downloads their models and makes them.

curl is a fake, which gives an archive made here: nothing is downloaded. Gazebo is not started; the
file of the world of the repository is the real one.
Run in the devcontainer: python3 -m unittest discover -s scripts/tests
"""

import contextlib
import hashlib
import io
import os
import sys
import tarfile
import tempfile
import textwrap
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest import mock

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))
import gazebo_worlds  # noqa: E402 (found by the line above)
from gazebo_worlds import Model, Place, World  # noqa: E402

# Gives $FAKE/archive for any address, and notes the address. FAKE_CURL is its status.
FAKE_CURL = textwrap.dedent(
    """\
    #!/bin/sh
    while [ $# -gt 1 ]; do
        [ "$1" = --output ] && cp "$FAKE/archive" "$2"
        shift
    done
    echo "$1" >> "$FAKE/addresses"
    exit "$FAKE_CURL"
    """
)

# Starts with an empty line, as some of the server do.
PARK = """
<?xml version="1.0"?>
<sdf version="1.5"><model name="park"><static>true</static><link name="link">
  <visual name="trees">
    <geometry><mesh><uri>model://park/trees.dae</uri></mesh></geometry>
    <material><script><name>Leaves</name></script></material>
  </visual>
  <visual name="road">
    <geometry><mesh><uri>model://park/road.dae</uri></mesh></geometry>
    <material><diffuse>1 0 0 1</diffuse></material>
  </visual>
  <collision name="hill"><geometry><heightmap>
    <uri>model://park/hill.png</uri><pos>0 0 -110</pos>
  </heightmap></geometry></collision>
  <visual name="hill"><geometry><heightmap>
    <texture><diffuse>file://media/dirt.png</diffuse><normal>file://media/flat.png</normal><size>5</size></texture>
    <uri>model://park/hill.png</uri><pos>0 0 -110</pos>
  </heightmap></geometry></visual>
</link></model></sdf>
"""


class GazeboWorldsTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name).resolve()
        curl = self.root / "bin/curl"
        curl.parent.mkdir()
        curl.write_text(FAKE_CURL)
        curl.chmod(0o755)
        self.pack({"park/model.sdf": PARK})
        self.model = Model("park", 151_000_000, self.sha256(), leaves="branch.png")
        self.replace("CACHE", self.root / "cache")
        self.replace("WORLDS", (World("flight", "ours"), self.world()))
        path = f"{self.root}/bin:{os.environ['PATH']}"
        changes = mock.patch.dict(os.environ, PATH=path, FAKE=str(self.root), FAKE_CURL="0")
        changes.start()
        self.addCleanup(changes.stop)

    def replace(self, name, value):
        change = mock.patch.object(gazebo_worlds, name, value)
        change.start()
        self.addCleanup(change.stop)

    def world(self, **changes):
        return World("far", "a park", (self.model,), **changes)

    def pack(self, files):
        with tarfile.open(self.root / "archive", "w:gz") as tar:
            for name, text in files.items():
                entry = tarfile.TarInfo(name)
                entry.size = len(text)
                tar.addfile(entry, io.BytesIO(text.encode()))

    def sha256(self):
        return hashlib.sha256((self.root / "archive").read_bytes()).hexdigest()

    def run_main(self, *arguments):
        """Returns the status, the lines for gazebo.sh, and what is said to the user."""
        with (
            contextlib.redirect_stdout(io.StringIO()) as output,
            contextlib.redirect_stderr(io.StringIO()) as said,
        ):
            status = gazebo_worlds.main(list(arguments))
        return status, output.getvalue().splitlines(), said.getvalue()

    def make(self, **changes):
        """Makes the world, and returns its content and its folder."""
        self.replace("WORLDS", (self.world(**changes),))
        status, lines, said = self.run_main("far")
        self.assertEqual(status, 0, said)
        file = Path(lines[0])
        return ET.parse(file).getroot().find("world"), file.parent

    def addresses(self):
        path = self.root / "addresses"
        return path.read_text().splitlines() if path.exists() else []

    def test_lists_the_worlds_and_what_is_left_to_download(self):
        status, before, _ = self.run_main()
        self.run_main("far")
        _, after, _ = self.run_main()

        self.assertEqual(status, 0)
        self.assertEqual(before, ["Worlds:", "  flight  ours", "  far     a park (151 MB to download)"])
        self.assertEqual(after[-1], "  far     a park")

    def test_gives_the_world_of_the_repository_as_it_is(self):
        status, lines, said = self.run_main("flight")

        gazebo = SCRIPTS.parent / "cpp/lib/sim/gazebo"
        self.assertEqual((status, lines, said), (0, [f"{gazebo}/flight.sdf", str(gazebo)], ""))
        self.assertFalse((self.root / "cache").exists())

    def test_downloads_a_model_once_and_says_it(self):
        _, first, said = self.run_main("far")
        _, second, said_again = self.run_main("far")

        self.assertIn("Downloading park, 151 MB", said)
        self.assertEqual(said_again, "")
        self.assertEqual(first, second)
        self.assertEqual(self.addresses(), ["http://models.gazebosim.org/park/model.tar.gz"])
        folders = [Path(folder) for folder in first[1].split(os.pathsep)]
        for name in ("quad/model.sdf", "park_here/model.sdf", "park/model.sdf"):
            self.assertTrue(any((folder / name).is_file() for folder in folders), name)

    def test_keeps_nothing_of_a_failed_download(self):
        for name, fault in (
            ("curl fails", lambda: mock.patch.dict(os.environ, FAKE_CURL="22")),
            ("another file", lambda: mock.patch.object(gazebo_worlds, "WORLDS", (other,))),
        ):
            other = World("far", "a park", (Model("park", 1, "0" * 64),))
            with self.subTest(name), fault():
                status, lines, said = self.run_main("far")

                self.assertEqual((status, lines), (1, []))
                self.assertIn("ERROR: ", said)
                self.assertEqual(list((self.root / "cache/models").iterdir()), [])

    def test_refuses_an_archive_that_writes_outside(self):
        self.pack({"../../outside": "x"})
        self.model = Model("park", 1, self.sha256())
        self.replace("WORLDS", (self.world(),))

        status, lines, _ = self.run_main("far")

        self.assertEqual((status, lines), (1, []))
        self.assertEqual(list(self.root.rglob("outside")), [])

    def test_refuses_an_unknown_world_with_the_list(self):
        status, lines, said = self.run_main("nowhere")

        self.assertEqual((status, lines), (1, []))
        self.assertIn("no world is named nowhere\nWorlds:\n  flight", said)

    def test_puts_the_models_in_the_place_of_the_ground_and_the_obstacles(self):
        content, _ = self.make()

        uris = [include.findtext("uri") for include in content.findall("include")]
        self.assertEqual(uris, ["model://quad", "model://park_here"])
        self.assertEqual(content.findall("model"), [])
        # What the programs and fly.sh look for, and the window.
        self.assertEqual(content.get("name"), "flight")
        self.assertEqual(content.findtext("include/pose"), "0 0 0.035 0 0 0")
        self.assertIsNotNone(content.find("gui/plugin[@filename='ChaseCamera']"))

    def test_keeps_the_flat_ground_of_a_world_that_has_none(self):
        content, _ = self.make(has_ground=False)

        uris = [include.findtext("uri") for include in content.findall("include")]
        self.assertEqual(uris, ["model://ground_lines", "model://quad", "model://park_here"])
        self.assertIsNotNone(content.find("model[@name='ground']"))

    def test_turns_the_models_so_that_the_drone_starts_at_the_origin(self):
        content, _ = self.make(start=Place(10, 20, 3, 90))

        pose = content.findall("include")[-1].find("pose")
        self.assertEqual(pose.get("degrees"), "true")
        # 10 m east and 20 m north of the models, facing north: they are 20 m behind, 10 m on the left.
        values = [float(value) for value in pose.text.split()]
        for value, expected in zip(values, [-20, 10, -3, 0, 0, -90], strict=True):
            self.assertAlmostEqual(value, expected)

    def test_changes_the_light_and_the_sky(self):
        usual, _ = self.make()
        changed, _ = self.make(has_shadows=False, has_sky=False)

        self.assertEqual(usual.findtext("light/cast_shadows"), "true")
        self.assertIsNotNone(usual.find("scene/sky"))
        self.assertEqual(changed.findtext("light/cast_shadows"), "false")
        self.assertIsNone(changed.find("scene/sky"))
        self.assertEqual(changed.findtext("scene/background"), "0 0 0 1")

    def test_replaces_what_only_the_former_gazebo_reads(self):
        _, folder = self.make(start=Place(10, 20, 3))

        model = ET.parse(folder / "park_here/model.sdf").getroot()
        trees = model.find(".//visual[@name='trees']/material")
        self.assertIsNone(trees.find("script"))
        self.assertEqual(trees.findtext("pbr/metal/albedo_map"), "model://park/branch.png")
        self.assertEqual(model.findtext(".//visual[@name='road']/material/diffuse"), "1 0 0 1")
        # Seen where the model is, and hit there too.
        self.assertEqual(model.findtext(".//visual//heightmap/pos"), "-10.000 -20.000 -3.000")
        self.assertIsNone(model.find(".//collision//heightmap/pos"))
        for name in ("diffuse", "normal"):
            uri = model.findtext(f".//heightmap/texture/{name}")
            image = folder / uri.removeprefix("model://")
            self.assertEqual(image.read_bytes()[:8], b"\x89PNG\r\n\x1a\n")

    def test_leaves_the_look_of_the_mesh_without_leaves(self):
        self.model = Model("park", 1, self.sha256())

        _, folder = self.make()

        model = ET.parse(folder / "park_here/model.sdf").getroot()
        self.assertIsNone(model.find(".//visual[@name='trees']/material"))


class CatalogueTest(unittest.TestCase):
    def test_names_each_world_and_each_archive_well(self):
        names = [world.name for world in gazebo_worlds.WORLDS]
        self.assertEqual(len(names), len(set(names)))
        self.assertEqual(names[0], "flight")
        for world in gazebo_worlds.WORLDS:
            self.assertRegex(world.name, "^[a-z_]+$")
            for model in world.models:
                self.assertRegex(model.sha256, "^[0-9a-f]{64}$")

    def test_does_not_turn_a_relief(self):
        moon = next(world for world in gazebo_worlds.WORLDS if world.name == "moon")
        self.assertEqual(moon.start.heading, 0)


if __name__ == "__main__":
    unittest.main()
