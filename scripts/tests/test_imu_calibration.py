"""Tests of scripts/imu_calibration.py, run as scripts/calibrate-imu.sh runs it, on made-up records.

A record is made from known values: a board turned in a room of known gravity and field, seen by
sensors of known offsets and scales, with noise. Run: python3 -m unittest discover -s scripts/tests
"""

import datetime
import math
import random
import re
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[1] / "imu_calibration.py"

sys.path.insert(0, str(SCRIPT.parent))
import imu_calibration  # noqa: E402 (found by the line above)

PERIOD = 0.028  # s, between two lines
GRAVITY = 9.80665
FIELD = (0.0, 20.0, -43.0)  # uT, in the room: X east, Y north, Z up

RATE_OFFSET = (0.017, 0.004, 0.016)
RATE_SCALE = (1.02, 0.98, 1.01)
ACCELERATION_OFFSET = (0.36, -0.07, -0.43)
ACCELERATION_SCALE = (1.0, 1.01, 0.99)
COMPASS_OFFSET = (-4.0, -12.0, -2.0)
COMPASS_SCALE = (1.05, 0.97, 0.98)

X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)
QUARTER = math.pi / 2

# From the chips up: X down, chips down, X up, Y down, Y up, then the chips down again.
SIX_FACES = ((Y, QUARTER), (Y, QUARTER), (Y, QUARTER), (Z, QUARTER), (Z, 2 * QUARTER), (X, QUARTER))

# The order that scripts/calibrate-imu.sh asks for, on the drone: nose up, left side up, nose down,
# right side up, upside down.
ORDER_OF_THE_SCRIPT = ((X, -QUARTER), (Z, -QUARTER), (Z, -QUARTER), (Z, -QUARTER), (Y, QUARTER))


def turned(vector, axis, angle):
    """Returns a vector fixed in the room as the board sees it once turned around its own axis."""
    cos, sin = math.cos(angle), -math.sin(angle)
    along = sum(a * v for a, v in zip(axis, vector)) * (1 - cos)
    cross = (
        axis[1] * vector[2] - axis[2] * vector[1],
        axis[2] * vector[0] - axis[0] * vector[2],
        axis[0] * vector[1] - axis[1] * vector[0],
    )
    return tuple(v * cos + c * sin + a * along for v, c, a in zip(vector, cross, axis))


class Board:
    """A board turned by hand, and the lines that imu-calibration-record writes of it."""

    def __init__(self, tilt=math.radians(2)):
        self.random = random.Random(1)
        self.room = [turned(axis, X, tilt) for axis in (X, Y, Z)]  # its axes, seen by the board
        self.field = FIELD
        self.time = 1.0
        self.rate_offset, self.rate_scale = RATE_OFFSET, RATE_SCALE
        self.compass_offset = COMPASS_OFFSET
        self.most_rate = math.inf  # rad/s, that the gyroscope can measure
        self.most_field = math.inf  # uT, that the compass can measure along an axis
        self.push = (0, 0, 0)  # m/s^2, of the hand on the board
        self.tremor = 0.0  # rad/s, of the hand that holds the board
        self.lines = []

    def measure(self, value, offset, scale, noise, counts):
        return " ".join(
            str(round((v / s + o + self.random.gauss(0, noise)) * counts))
            for v, o, s in zip(value, offset, scale)
        )

    def step(self, rate):
        """Turns the board at a rate, in its own axes, for the time of a line."""
        speed = math.sqrt(sum(r * r for r in rate))
        if speed > 0:
            axis = tuple(r / speed for r in rate)
            self.room = [turned(direction, axis, speed * PERIOD) for direction in self.room]
        self.time += PERIOD
        rate = [max(-self.most_rate, min(r, self.most_rate)) for r in rate]
        up = [GRAVITY * v + p for v, p in zip(self.room[2], self.push)]
        field = [sum(f * self.room[i][k] for i, f in enumerate(self.field)) for k in range(3)]
        self.lines.append(
            f"I ({self.time:.3f}) imu-record: CAL {round(self.time * 1e6)} 28 "
            + self.measure(rate, self.rate_offset, self.rate_scale, 0.003, 1e4)
            + " "
            + self.measure(up, ACCELERATION_OFFSET, ACCELERATION_SCALE, 0.05, 1e3)
            + " "
            + self.compass(field)
        )

    def compass(self, field):
        text = self.measure(field, self.compass_offset, COMPASS_SCALE, 0.4, 1e2)
        overflows = max(abs(int(count)) for count in text.split()) > self.most_field * 1e2
        return "none" if overflows else text

    def hold(self, seconds):
        for k in range(round(seconds / PERIOD)):
            shake = self.tremor * math.sin(2 * math.pi * 4 * k * PERIOD)
            self.step((shake, -shake, 0.5 * shake))

    def turn(self, axis, angle, seconds=1.5):
        """Turns as a hand does: it starts and stops smoothly."""
        steps = round(seconds / PERIOD)
        for k in range(steps):
            share = (1 - math.cos(2 * math.pi * (k + 0.5) / steps)) / steps
            self.step(tuple(a * angle * share / PERIOD for a in axis))

    def show(self, faces=SIX_FACES):
        for axis, angle in faces:
            self.turn(axis, angle)
            self.hold(3)

    def tumble(self, seconds=60, axes=(1, 1, 1), jerk=0):
        """Turns slowly in every direction, around some of its axes. A jerk, in m/s^2, comes each
        second."""
        for k in range(round(seconds / PERIOD)):
            t = k * PERIOD
            rate = (math.sin(0.31 * t), 0.9 * math.cos(0.23 * t), 0.8 * math.sin(0.17 * t + 1))
            if jerk and k % 36 == 0:
                self.push = tuple(self.random.uniform(-jerk, jerk) for _ in range(3))
            elif k % 36 == 8:
                self.push = (0, 0, 0)
            self.step(tuple(a * r for a, r in zip(axes, rate)))


def whole_record():
    board = Board()
    board.hold(5)
    board.show()
    board.tumble()
    return board


class ImuCalibrationTest(unittest.TestCase):
    def run_on(self, text):
        with tempfile.TemporaryDirectory() as folder:
            record = Path(folder) / "record.log"
            record.write_text(text)
            return subprocess.run(
                [sys.executable, "-I", SCRIPT, record], capture_output=True, text=True, check=False
            )

    def values_of(self, lines):
        """Runs the tool on lines it accepts, and returns the vectors of the C++ it prints."""
        result = self.run_on("\n".join(lines) + "\n")
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        number = r"(-?\d+\.\d+)F"
        vector = rf"\{{\.x = {number}, \.y = {number}, \.z = {number}\}}"
        values = {}
        for name in ("gyroscope", "accelerometer", "compass"):
            match = re.search(
                rf"\.{name} = \{{\.offset = {vector},\s+\.scale = {vector}\}},", result.stdout
            )
            self.assertIsNotNone(match, result.stdout)
            numbers = [float(n) for n in match.groups()]
            values[name] = (numbers[:3], numbers[3:])
        match = re.search(rf"\.up = Vector3{vector},", result.stdout)
        self.assertIsNotNone(match, result.stdout)
        values["up"] = [float(n) for n in match.groups()]
        return values

    def assert_near(self, found, expected, gap):
        for f, e in zip(found, expected):
            self.assertAlmostEqual(f, e, delta=gap, msg=f"{found} against {expected}")

    def assert_the_values(self, lines):
        values = self.values_of(lines)
        self.assert_near(values["gyroscope"][0], RATE_OFFSET, 0.0005)
        self.assert_near(values["gyroscope"][1], RATE_SCALE, 0.005)
        self.assert_near(values["accelerometer"][0], ACCELERATION_OFFSET, 0.03)
        self.assert_near(values["accelerometer"][1], ACCELERATION_SCALE, 0.005)
        self.assert_near(values["compass"][0], COMPASS_OFFSET, 0.5)
        self.assert_near(values["compass"][1], COMPASS_SCALE, 0.01)
        up = turned(Z, X, math.radians(2))
        cos = sum(a * b for a, b in zip(values["up"], up))
        self.assertLess(math.degrees(math.acos(min(cos, 1.0))), 0.2)

    def assert_refused(self, board, *texts):
        result = self.run_on("\n".join(board.lines) + "\n")
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        self.assertNotIn(".offset", result.stdout)
        for text in texts:
            self.assertIn(text, result.stderr)
        return [line for line in result.stderr.splitlines() if line.startswith("- ")]

    def test_finds_the_values(self):
        self.assert_the_values(whole_record().lines)

    def test_a_hole_is_left_out(self):
        lines = whole_record().lines
        # A line in 40 lost, and one cut in the middle, the next one written after it.
        lines = [line for k, line in enumerate(lines) if k % 40 != 7]
        lines[500] = lines[500][:60] + lines.pop(501)
        self.assert_the_values(lines)

    def test_lines_lost_here_and_there_are_filled(self):
        # One in ten: five times further off when the rate around a hole is not used.
        lost = random.Random(6)
        lines = [line for line in whole_record().lines if lost.random() > 0.1]
        self.assert_near(self.values_of(lines)["gyroscope"][1], RATE_SCALE, 0.003)

    def test_a_long_hole_in_a_turn_is_not_a_slow_turn(self):
        board = Board()
        board.hold(5)
        for axis, angle in SIX_FACES:
            board.turn(axis, angle)
            del board.lines[-30:-15]
            board.hold(3)
        board.tumble()

        self.assert_the_values(board.lines)

    def test_the_faces_may_be_shown_from_flat(self):
        # As with a cable at the bench of 2026-12-22: back to flat between two faces, and slowly.
        board = Board()
        board.hold(20)
        for axis, angle in ((X, QUARTER), (X, -QUARTER), (Y, QUARTER), (Y, -QUARTER)):
            board.turn(axis, angle, 5)
            board.hold(8)
            board.turn(axis, -angle, 5)
        board.turn(X, 2 * QUARTER, 6)
        board.hold(3)
        board.tumble()

        self.assert_the_values(board.lines)

    def test_the_order_of_the_script_is_enough(self):
        board = Board()
        board.hold(5)
        board.show(ORDER_OF_THE_SCRIPT)
        board.tumble()

        self.assert_the_values(board.lines)

    def test_a_hand_that_trembles_holds_the_board_still(self):
        # As much as the hand of the bench of 2026-12-22.
        board = Board()
        board.hold(5)
        board.tremor = 0.07
        board.show(ORDER_OF_THE_SCRIPT)
        board.tumble()

        self.assert_the_values(board.lines)

    def test_a_last_line_cut_is_not_a_measure(self):
        lines = whole_record().lines
        whole = self.run_on("\n".join(lines) + "\n").stdout.splitlines()[0]
        cut = self.run_on("\n".join([*lines, lines[-1][:-1]])).stdout.splitlines()[0]
        self.assertEqual(cut, whole)

    def test_the_quality_says_the_face_up_at_the_start(self):
        result = self.run_on("\n".join(whole_record().lines) + "\n")
        self.assertRegex(result.stdout, r"level: 2\.0 deg .* the top up")

    def test_warns_of_a_field_that_is_not_that_of_the_earth(self):
        board = Board()
        board.field = (0.0, 8.0, -17.0)
        board.hold(5)
        board.show()
        board.tumble()

        result = self.run_on("\n".join(board.lines) + "\n")
        self.assertIn("25 to 65 uT", result.stdout + result.stderr)
        self.assertNotIn("25 to 65 uT", self.run_on("\n".join(whole_record().lines) + "\n").stdout)

    def test_the_output_says_the_day(self):
        result = self.run_on("\n".join(whole_record().lines) + "\n")
        self.assertIn(datetime.date.today().isoformat(), result.stdout)

    def test_refuses_an_empty_record(self):
        result = self.run_on("I (0.1) imu-calibration-record started\n")
        self.assertEqual(result.returncode, 1)
        self.assertIn("no measure", result.stderr)

    def test_refuses_a_start_that_moves(self):
        board = Board()
        board.hold(2)
        board.show()
        board.tumble()

        problems = self.assert_refused(board, "at the start")
        self.assertEqual(len(problems), 1, problems)

    def test_refuses_a_board_picked_up_at_once(self):
        # Held 8 degrees off, still, for long enough: not the level ground.
        board = Board()
        board.hold(0.8)
        board.turn(X, math.radians(8), 0.5)
        board.hold(4)
        board.show()
        board.tumble()

        self.assert_refused(board, "at the start")

    def test_refuses_a_start_that_creeps(self):
        # One degree a second: neither the offset of the gyroscope nor the level.
        board = Board()
        board.turn(Y, math.radians(6), 6)
        board.show()
        board.tumble()

        self.assert_refused(board, "at the start")

    def test_refuses_a_start_in_the_hand(self):
        board = Board()
        board.tremor = 0.04
        board.hold(5)
        board.tremor = 0.0
        board.show()
        board.tumble()

        self.assert_refused(board, "at the start")

    def test_a_hole_as_the_debugger_attaches_is_not_a_start_that_moves(self):
        board = Board()
        board.random.seed(2)
        board.hold(6)
        del board.lines[1:11]
        board.show()
        board.tumble()

        self.assert_the_values(board.lines)

    def test_the_jerks_of_the_hand_do_not_move_the_values(self):
        board = Board()
        board.hold(5)
        board.show()
        board.tumble(jerk=4)

        self.assert_the_values(board.lines)

    def test_refuses_a_start_that_turns_steadily(self):
        board = Board()
        board.rate_offset = (0.09, 0.0, 0.02)
        board.hold(5)
        board.show()
        board.tumble()

        self.assert_refused(board, "it turned at 5.")

    def test_says_that_lines_are_missing_and_nothing_else(self):
        board = whole_record()
        board.lines = [line for k, line in enumerate(board.lines) if k % 5 > 1]

        problems = self.assert_refused(board, "are missing")
        self.assertEqual(len(problems), 1, problems)

    def test_names_the_face_where_the_board_was_pushed(self):
        board = Board()
        board.hold(5)
        for axis, angle in ORDER_OF_THE_SCRIPT:
            board.turn(axis, angle)
            # The second face, X up, on something that pushes it.
            board.push = (0.4, 0, 0) if board.room[2][0] > 0.9 else (0, 0, 0)
            board.hold(3)
            board.push = (0, 0, 0)
        board.tumble()

        problems = self.assert_refused(board, "the X arrow up")
        self.assertEqual(len(problems), 1, problems)

    def test_refuses_a_scale_out_of_range(self):
        board = Board()
        board.rate_scale = (1.0, 1.3, 1.0)
        board.hold(5)
        board.show()
        board.tumble()

        self.assert_refused(board, "scales of the gyroscope")

    def test_names_the_face_missing(self):
        board = Board()
        board.hold(5)
        board.show(((Y, QUARTER), (Y, QUARTER), (Y, QUARTER), (Z, -QUARTER), (X, QUARTER)))
        board.tumble()

        problems = self.assert_refused(board, "the Y arrow down")
        self.assertEqual(len(problems), 1, problems)

    def test_refuses_an_axis_hardly_turned(self):
        board = Board()
        board.hold(5)
        board.show(SIX_FACES[:-1])
        board.tumble(axes=(0, 1, 1))

        self.assert_refused(board, "around its X arrow")

    def test_refuses_a_field_seen_from_too_few_directions(self):
        board = Board()
        board.hold(5)
        for _ in range(5):
            board.turn(Z, 4 * QUARTER, 6)

        self.assert_refused(board, "in every direction")

    def test_the_noise_of_a_board_at_rest_is_not_every_direction(self):
        board = Board()
        board.hold(40)

        self.assert_refused(board, "in every direction")

    def test_says_that_the_compass_overflows(self):
        board = Board()
        board.compass_offset = (100.0, 0.0, 0.0)
        board.most_field = 130
        board.hold(5)
        board.show()
        board.tumble()

        problems = self.assert_refused(board, "something magnetic")
        self.assertEqual(len(problems), 1, problems)

    def test_says_that_the_compass_does_not_answer(self):
        board = whole_record()
        board.lines = [" ".join([*line.split()[:-3], "lost"]) for line in board.lines]

        problems = self.assert_refused(board, "does not answer")
        self.assertEqual(len(problems), 1, problems)

    def test_refuses_a_field_disturbed_for_a_part(self):
        for disturbed in ((0.0, 40.0, -43.0), (20.0, 20.0, -43.0)):
            with self.subTest(disturbed=disturbed):
                board = Board()
                board.hold(5)
                board.show()
                board.tumble(30)
                board.field = disturbed
                board.tumble(30)

                self.assert_refused(board, "away from metal")

    def test_refuses_turns_that_the_gyroscope_did_not_follow(self):
        board = Board()
        board.most_rate = 0.4
        board.hold(5)
        board.show()
        board.tumble()

        self.assert_refused(board, "more slowly")

    def test_refuses_a_tilted_start(self):
        board = Board(tilt=math.radians(20))
        board.hold(5)
        board.turn(X, math.radians(-20))
        board.show()
        board.tumble()

        self.assert_refused(board, "level ground")


class GuideTest(unittest.TestCase):
    """What the guide says to the owner, on a record already written: it reads it as it came."""

    def guide(self, board):
        """Returns whether the guide went to its end, and all that it said."""
        said = []
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "record.log"
            path.write_text("\n".join(board.lines) + "\n")
            record = imu_calibration.Record(path, silence=0.01)
            is_done = imu_calibration.guide(record, said.append)
        return is_done, "\n".join(said)

    def test_goes_on_as_soon_as_each_face_is_seen(self):
        board = Board()
        board.hold(6)
        board.tremor = 0.07
        board.show(ORDER_OF_THE_SCRIPT)
        board.tumble()

        is_done, said = self.guide(board)

        self.assertTrue(is_done, said)
        faces = ["the nose up", "the left side up", "the nose down", "the right side up", "upside down"]
        places = [said.index(face) for face in faces]
        self.assertEqual(places, sorted(places), said)
        self.assertNotIn("already", said)
        self.assertIn("8 of 8", said)

    def test_says_that_a_face_is_not_the_one_asked(self):
        # As at the bench of 2026-12-22: the left side up again, in the place of the right one.
        board = Board()
        board.hold(6)
        board.show((*ORDER_OF_THE_SCRIPT[:3], (Z, QUARTER)))

        is_done, said = self.guide(board)

        self.assertFalse(is_done)
        self.assertRegex(said, r"the left side up .*already seen")
        self.assertNotIn("upside down", said)

    def test_takes_the_faces_in_another_order(self):
        board = Board()
        board.hold(6)
        board.show(((X, QUARTER), (Z, -QUARTER), (Z, -QUARTER), (Z, -QUARTER), (Y, -QUARTER)))
        board.tumble()

        is_done, said = self.guide(board)

        self.assertTrue(is_done, said)
        self.assertNotIn("already", said)

    def test_says_why_it_does_not_see_a_face(self):
        between = Board()
        between.hold(6)
        between.turn(X, QUARTER / 2)
        between.hold(15)
        shaken = Board()
        shaken.hold(6)
        shaken.turn(X, QUARTER)
        shaken.tremor = 0.3
        shaken.hold(15)

        self.assertIn("between two faces", self.guide(between)[1])
        self.assertIn("hold it still, against", self.guide(shaken)[1])

    def test_asks_for_the_turns_that_miss(self):
        board = Board()
        board.hold(6)
        board.show(ORDER_OF_THE_SCRIPT)
        board.tumble(axes=(0, 1, 1))

        is_done, said = self.guide(board)

        self.assertFalse(is_done)
        self.assertIn("more around its X arrow", said)

    def test_says_at_once_that_the_compass_overflows(self):
        board = Board()
        board.compass_offset = (0.0, 0.0, -100.0)
        board.most_field = 130
        board.hold(8)

        is_done, said = self.guide(board)

        self.assertFalse(is_done)
        self.assertIn("something magnetic", said)

    def test_says_that_the_start_moved(self):
        board = Board()
        board.hold(2)
        board.show(ORDER_OF_THE_SCRIPT)

        is_done, said = self.guide(board)

        self.assertFalse(is_done)
        self.assertIn("it moved", said)

    def test_says_that_the_board_tells_nothing_more(self):
        board = Board()
        board.hold(6)
        board.show(ORDER_OF_THE_SCRIPT[:2])

        is_done, said = self.guide(board)

        self.assertFalse(is_done)
        self.assertIn("tells nothing more", said)

    def test_says_at_once_that_the_compass_does_not_answer(self):
        board = Board()
        board.hold(6)
        board.lines = [" ".join([*line.split()[:-3], "lost"]) for line in board.lines]

        is_done, said = self.guide(board)

        self.assertFalse(is_done)
        self.assertIn("does not answer", said)


if __name__ == "__main__":
    unittest.main()
