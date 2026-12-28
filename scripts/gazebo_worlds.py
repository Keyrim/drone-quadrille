"""The worlds of the simulated drone: lists them, and gets one ready for Gazebo.

Usage: python3 -I scripts/gazebo_worlds.py [<world>]

Without a world, it prints the list. With one, it downloads the models that are not there yet, makes
the file of the world, and prints two lines: that file, then the folders where Gazebo finds its
models. What it says meanwhile, the progress of a download included, goes to stderr.

`flight` is cpp/lib/sim/gazebo/flight.sdf, as it is. Each other world is made from it: its window, its
plugins and its drone, with other models in the place of its ground and of its obstacles. So all of
them are named `flight` for Gazebo, and have the drone at the origin, on the ground, facing east: what
flies in one flies in the others.

What is downloaded and made is in cpp/.cache/gazebo/, which may be deleted at any time.
"""

import contextlib
import hashlib
import math
import os
import random
import struct
import subprocess
import sys
import tarfile
import tempfile
import xml.etree.ElementTree as ET
import zlib
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
GAZEBO = ROOT / "cpp/lib/sim/gazebo"
CACHE = ROOT / "cpp/.cache/gazebo"

# The models of the former Gazebo, by the maintainers of Gazebo. It has no HTTPS: the SHA-256 of each
# archive is checked.
SERVER = "http://models.gazebosim.org"

MEGABYTE = 1_000_000
DUST_TILE = 30  # m, the side of the texture of a relief, repeated


class NotReady(Exception):
    """Says why a world is not ready."""


@dataclass(frozen=True)
class Place:
    """Where something is: x, y and z in metres, and the heading in degrees."""

    x: float = 0
    y: float = 0
    z: float = 0
    heading: float = 0

    def seen_from(self, start):
        """This place, in the axes of another one."""
        turn = math.radians(-start.heading)
        east, north = self.x - start.x, self.y - start.y
        return Place(
            math.cos(turn) * east - math.sin(turn) * north,
            math.sin(turn) * east + math.cos(turn) * north,
            self.z - start.z,
            self.heading - start.heading,
        )


@dataclass(frozen=True)
class Model:
    name: str  # on the server, and of the folder in its archive
    size: int  # of the archive, in bytes
    sha256: str
    place: Place = Place()
    leaves: str = ""  # the texture, in the model, of what had a material of the former Gazebo

    @property
    def folder(self):
        """Holds the model once it is downloaded; another archive is another folder."""
        return CACHE / "models" / f"{self.name}-{self.sha256[:12]}"


@dataclass(frozen=True)
class World:
    name: str
    description: str
    models: tuple = ()  # none: the world of the repository
    start: Place = Place()  # of the drone, among the models
    has_ground: bool = True  # False: the flat ground of `flight`, and its lines, are kept
    has_shadows: bool = True
    has_sky: bool = True  # False: it is black

    @property
    def missing(self):
        """The models left to download."""
        return [model for model in self.models if not model.folder.is_dir()]


WORLDS = (
    World("flight", "flat ground, with a loop of five gates, posts and slopes"),
    World(
        "baylands",
        "a large park: roads, paths and trees",
        (
            Model(
                "baylands",
                150_768_931,
                "18bce28a1ae89a146b57218653d773ed432d4bd381252ffb19102af98f7e952c",
                leaves="media/Textures/Branch.png",
            ),
        ),
        start=Place(-205, -155, 0.914),
        # With them, a laptop only just draws the trees at real time.
        has_shadows=False,
    ),
    World(
        "sonoma",
        "the Sonoma raceway: a race track in the hills",
        (
            Model(
                "sonoma_raceway",
                8_370_051,
                "592923733fd44dfee8db56d62f216b87a16a178b91942c66a7014d1f9715895a",
            ),
        ),
        start=Place(284, -136, 7.532, 151),
    ),
    World(
        "san_carlos",
        "a town by the San Carlos airport, its buildings plain blocks",
        (
            Model(
                "ksql_airport",
                26_057_447,
                "c58c1f6924433d0a1a09589806515c9fbb8e0a5b6de7c155620135b1c70a9a0f",
            ),
        ),
        start=Place(-25, -25, 3.53, -117),
    ),
    World(
        "bando",
        "abandoned: a parking garage, a power plant and a ruin",
        (
            Model(
                "parking_garage",
                681_325,
                "f79d378c14bdf49f148f4fbbe809159cd1c6c03fc10390aed661f3a83f759468",
                place=Place(60, -30, 0, 0),
            ),
            Model(
                "powerplant",
                2_888_209,
                "95874704105583ae34e70cc0ee01f6feb1145d03346346ef062966dbd632ab0d",
                place=Place(100, 45, 0, 0),
            ),
            Model(
                "collapsed_industrial",
                1_153_407,
                "1a9e04c0fbb8dedd89365ae7294291339516791ed29b86a84a6d000454504f71",
                place=Place(25, 35, 0, 0),
            ),
        ),
        has_ground=False,
    ),
    World(
        "moon",
        "a plain of the Moon, and a pit 100 m deep to dive into",
        (
            Model(
                "lunar_tranquillitatis_pit",
                492_784,
                "eee2be080be6a4539d258d1cc85ab6fc0ccc808b2ac72fdd9aa18481fa135c62",
            ),
        ),
        start=Place(-90, 77, 115.72),
        has_sky=False,
    ),
)


def say(text):
    print(text, file=sys.stderr, flush=True)


def megabytes(size):
    return f"{max(size / MEGABYTE, 1):.0f} MB"


def list_worlds():
    """The worlds, one per line, with what the first start of each downloads."""
    width = max(len(world.name) for world in WORLDS)
    lines = ["Worlds:"]
    for world in WORLDS:
        size = sum(model.size for model in world.missing)
        note = f" ({megabytes(size)} to download)" if size else ""
        lines.append(f"  {world.name:{width}}  {world.description}{note}")
    return "\n".join(lines)


def download(model):
    """Puts a model in its folder, whole, or raises NotReady and leaves nothing."""
    url = f"{SERVER}/{model.name}/model.tar.gz"
    model.folder.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=model.folder.parent, prefix=".download-") as temporary:
        archive = Path(temporary) / "model.tar.gz"
        say(f"Downloading {model.name}, {megabytes(model.size)}, from {SERVER}")
        # It draws its progress on stderr. It gives up on a server that no longer sends.
        command = ["curl", "--fail", "--location", "--show-error", "--progress-bar"]
        command += ["--connect-timeout", "15", "--speed-limit", "1000", "--speed-time", "30"]
        status = subprocess.run([*command, "--output", archive, url]).returncode
        if status != 0:
            raise NotReady(f"{model.name} is not downloaded: curl ended with {status}, for {url}")
        with archive.open("rb") as file:
            if hashlib.file_digest(file, "sha256").hexdigest() != model.sha256:
                raise NotReady(f"{url} is not the file expected: its SHA-256 differs")
        say(f"Unpacking {model.name}")
        unpacked = Path(temporary) / "unpacked"
        try:
            with tarfile.open(archive) as tar:
                tar.extractall(unpacked, filter="data")
        except (tarfile.TarError, OSError) as error:
            raise NotReady(f"{model.name} is not unpacked: {error}") from error
        # Last, and at once: a folder that is there is a model that is whole.
        unpacked.rename(model.folder)


def png(width, height, pixels):
    """An image, from its rows of red, green and blue bytes."""

    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    rows = b"".join(b"\0" + pixels[y * width * 3 : (y + 1) * width * 3] for y in range(height))
    header = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    start = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header)
    return start + chunk(b"IDAT", zlib.compress(rows)) + chunk(b"IEND", b"")


def flat_normal():
    """The texture of a surface without bumps."""
    side = 16
    return png(side, side, bytes((128, 128, 255)) * side * side)


def dust():
    """Grey spots of several sizes, the same at each call: without them, nothing tells the speed."""
    side = 256
    noise = random.Random(1)
    greys = [118.0] * (side * side)
    for cells, strength in ((8, 26), (32, 22), (128, 18)):
        spots = [[noise.uniform(-strength, strength) for _ in range(cells)] for _ in range(cells)]
        step = side // cells
        for y in range(side):
            row, down = y // step, (y % step) / step
            above, below = spots[row], spots[(row + 1) % cells]
            for x in range(side):
                column, along = x // step, (x % step) / step
                after = (column + 1) % cells
                top = above[column] * (1 - along) + above[after] * along
                bottom = below[column] * (1 - along) + below[after] * along
                greys[y * side + x] += top * (1 - down) + bottom * down
    return png(side, side, b"".join(bytes((int(grey),)) * 3 for grey in greys))


def element(tag, text=None, *children):
    made = ET.Element(tag)
    made.text = text
    made.extend(children)
    return made


def write_model(model, place, folder):
    """Writes the model that Gazebo loads at a place: the one downloaded, without what only the former
    Gazebo reads. It takes the meshes and the textures where they are."""
    path = model.folder / model.name / "model.sdf"
    try:
        # Some start with an empty line, which XML does not allow.
        tree = ET.ElementTree(ET.fromstring(path.read_bytes().lstrip()))
    except (OSError, ET.ParseError) as error:
        raise NotReady(f"the model {model.name} is not readable: {error}") from error
    folder.mkdir(parents=True)

    # A material of Ogre 1. Without one, Gazebo takes that of the mesh.
    for visual in tree.iter("visual"):
        material = visual.find("material")
        if material is None or material.find("script") is None:
            continue
        visual.remove(material)
        if model.leaves:
            texture = element("albedo_map", f"model://{model.name}/{model.leaves}")
            metal = element("metal", None, texture, element("roughness", "1"), element("metalness", "0"))
            looks = [element("diffuse", "1 1 1 1"), element("double_sided", "true")]
            visual.append(element("material", None, *looks, element("pbr", None, metal)))

    # A relief is seen where its `pos` says, whatever the place of the model, and is hit where the model
    # is, whatever its `pos`. Neither turns what is seen: a world with a relief starts at the heading 0.
    for relief in tree.iter("heightmap"):
        if relief.find("pos") is not None:
            relief.remove(relief.find("pos"))
    for relief in tree.iterfind(".//visual//heightmap"):
        relief.append(element("pos", f"{place.x:.3f} {place.y:.3f} {place.z:.3f}"))
    # Its textures: those of the former Gazebo are not installed with this one.
    textures = [texture for relief in tree.iter("heightmap") for texture in relief.findall("texture")]
    if textures:
        (folder / "dust.png").write_bytes(dust())
        (folder / "flat_normal.png").write_bytes(flat_normal())
    for texture in textures:
        texture.find("diffuse").text = f"model://{folder.name}/dust.png"
        texture.find("normal").text = f"model://{folder.name}/flat_normal.png"
        texture.find("size").text = str(DUST_TILE)

    tree.write(folder / "model.sdf", encoding="utf-8", xml_declaration=True)
    version = tree.getroot().get("version")
    (folder / "model.config").write_text(
        f'<?xml version="1.0"?>\n<model><name>{folder.name}</name>'
        f'<sdf version="{version}">model.sdf</sdf></model>\n'
    )


def write_world(world, folder):
    """Writes the world in a folder, with its models; returns its file."""
    ET.register_namespace("gz", "http://gazebosim.org/schema")
    tree = ET.parse(GAZEBO / "flight.sdf")
    content = tree.getroot().find("world")
    kept = {"model://quad"} if world.has_ground else {"model://quad", "model://ground_lines"}
    for child in content.findall("include"):
        if child.findtext("uri") not in kept:
            content.remove(child)
    if world.has_ground:
        content.remove(content.find("model[@name='ground']"))
    if not world.has_shadows:
        content.find("light/cast_shadows").text = "false"
    if not world.has_sky:
        content.find("scene").remove(content.find("scene/sky"))
        content.find("scene/background").text = "0 0 0 1"
        for view in content.iter("background_color"):
            view.text = "0 0 0"
    for model in world.models:
        name = f"{model.name}_here"  # not that of the model downloaded, which Gazebo finds too
        place = model.place.seen_from(world.start)
        write_model(model, place, folder / name)
        pose = element("pose", f"{place.x:.3f} {place.y:.3f} {place.z:.3f} 0 0 {place.heading:.3f}")
        pose.set("degrees", "true")
        include = [element("uri", f"model://{name}"), element("name", model.name), pose]
        content.append(element("include", None, *include))
    tree.write(folder / "world.sdf", encoding="utf-8", xml_declaration=True)
    return folder / "world.sdf"


def get_ready(world):
    """Returns the file of a world and the folders of its models, once Gazebo can load it."""
    if not world.models:
        return GAZEBO / "flight.sdf", [GAZEBO]
    for model in world.missing:
        download(model)
    # Made again each time, from the flight.sdf of now.
    worlds = CACHE / "worlds"
    worlds.mkdir(parents=True, exist_ok=True)
    folder = worlds / world.name
    with tempfile.TemporaryDirectory(dir=worlds, prefix=".make-") as temporary:
        made = Path(temporary) / "made"
        made.mkdir()
        write_world(world, made)
        if folder.exists():
            folder.rename(Path(temporary) / "former")
        made.rename(folder)
    return folder / "world.sdf", [GAZEBO, folder, *(model.folder for model in world.models)]


def main(arguments):
    if not arguments:
        print(list_worlds())
        return 0
    world = next((world for world in WORLDS if [world.name] == arguments), None)
    if world is None:
        say(f"ERROR: no world is named {' '.join(arguments)}\n{list_worlds()}")
        return 1
    try:
        file, folders = get_ready(world)
    except NotReady as error:
        say(f"ERROR: {error}")
        return 1
    print(file)
    print(os.pathsep.join(str(folder) for folder in folders))
    return 0


if __name__ == "__main__":
    with contextlib.suppress(KeyboardInterrupt):
        sys.exit(main(sys.argv[1:]))
    sys.exit(130)
