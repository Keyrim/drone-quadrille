"""Computes the calibration of the IMU from a record of its raw measures.

Usage: python3 -I scripts/imu_calibration.py [--guide] <record>

The record holds the CAL lines of imu-calibration-record (cpp/lib/imu/tests/stm32f405/), whatever
else is around them: the board still on level ground, then on each of its six faces, then turned
slowly in every direction (docs/process/setup.md). A measure is corrected as
(raw - offset) * scale, along each axis of its sensor.

Prints the quality of the calibration, then its values, as the C++ of an ImuConfig. Exits 1 when
the record does not allow a good one, with a line for each thing to do again.

With --guide, reads the record as it is written instead, and says each gesture once the one before
is seen. Exits 0 at the last one, and 1 when the record cannot be good any more.
"""

import datetime
import math
import re
import statistics
import sys
import time
from pathlib import Path
from typing import NamedTuple

GRAVITY = 9.80665  # m/s^2
SAMPLE = 0.001  # s, between two samples of the IMU
MOST_HOLE = 0.1  # s, of lines lost, that the lines around it can fill
MOST_LOST = 0.2  # of the time of the record

STILL_RATE = 0.05  # rad/s, of the mean, around the rate of the board at rest
STILL_TREMOR = 0.15  # rad/s, around the mean: a hand that holds the board makes up to 0.1
STILL_ACCELERATION = 0.3  # m/s^2, around the mean
STILL_LINES = 6  # on each side of a line that is still
STILL_TIME = 1.0  # s, the least of a still part: less than the owner is asked
START_TIME = 3.0  # s, the least of the first one
START_USED = 5.0  # s, the most of it that is used: its end may be the start of a slow turn
START_TREMOR = 0.02  # rad/s, around the mean: on the ground, under 0.003 at the bench
START_DRIFT = 0.1  # m/s^2, from its first second to its last: 0.6 degree of tilt
START_BEFORE = 0.5  # s, when the first one has begun: later, the board was moved to it
FACE_COS = 0.8  # the least share of the gravity along the axis of a face
FACE_LINES = 20  # the least of a face, the board moving, to check the accelerometer on it
FACE_RATE = 2.0  # rad/s, the most of them
TURN_LINES = 72  # 2 s, of a turn for the scale of the gyroscope: short enough for its offset
TURN_EVERY = 24  # lines, between the starts of two turns
TURN_AROUND = 4  # lines, on each side of an end of a turn, for the gravity there
TURN_GRAVITY = 0.05  # of the gravity, the most that the hand adds there
TURN_LEAST = 0.3  # rad, less tells nothing
TURN_OUT = 3  # times the median gap, a turn is left out: the hand pushed the board
EARTH_FIELD = (25, 65)  # uT
LEAST_FIELD = 15.0  # uT, under that of the Earth anywhere: less is the noise of a board at rest
FIELD_LINES = 5  # the least in each of the 8 directions
MOST_UNREAD = 5  # lines without a field
FIELD_SHARE = 0.2  # the least of the field along each axis, to be in one of them

MOST_RATE_OFFSET = math.radians(5)  # rad/s
MOST_TILT = 10  # degrees, of the board at the start
LEAST_TURN = 150  # degrees around each axis, as the gravity sees them, all the turns together
MOST_GRAVITY_GAP = 0.01  # of the gravity, on a face
MOST_TURN_GAP = 3  # degrees, the median, between the gyroscope and the gravity after a turn
MOST_FIELD_SPREAD = 0.03  # of the field, its standard deviation
SCALES = (0.8, 1.2)

GUIDE_LINES = 10  # between two looks of the guide at the record
GUIDE_START = 6.0  # s, still at the start
GUIDE_HOLD = 54  # lines, 1.5 s, of a face held
GUIDE_HINT = 360  # lines, 10 s, without a face before the guide says why
GUIDE_TURNS = (30.0, 180.0)  # s, the least and the most of the turns in every direction
FIRST_LINE = 15.0  # s, the most before it: the reset of the board, then the J-Link
SILENCE = 3.0  # s, the most between two lines

AXES = ("its X arrow", "its Y arrow", "the axis out of its chips")
# On the drone, and on the GY-86 (its mounting: docs/hardware/hardware.md), in the order asked.
FACES = {
    (2, 1): "the top up (the chips up)",
    (1, -1): "the nose up (the Y arrow down)",
    (0, 1): "the left side up (the X arrow up)",
    (1, 1): "the nose down (the Y arrow up)",
    (0, -1): "the right side up (the X arrow down)",
    (2, -1): "upside down (the chips down)",
}

COMPASS_OVERFLOWS = "something magnetic is too close to the GY-86, its compass overflows: move it away"

LINE = re.compile(
    r"CAL (\d+) (\d+)" + r" (-?\d+)" * 6 + r"(?:" + r" (-?\d+)" * 3 + r"| (none|lost))\s*$"
)


class Sample(NamedTuple):
    """A line of the record."""

    time: float  # s
    step: float  # s, since the line before
    hole: float  # s, of this step, that no sample tells
    rate: tuple  # rad/s, the mean since the line before
    acceleration: tuple  # m/s^2, the mean over the samples of the line
    field: tuple  # uT, or why it is missing: "none", the compass overflowed, or "lost"


class Correction(NamedTuple):
    """What corrects a sensor."""

    offset: tuple = (0.0, 0.0, 0.0)
    scale: tuple = (1.0, 1.0, 1.0)

    def of(self, raw):
        return tuple((r - o) * s for r, o, s in zip(raw, self.offset, self.scale))


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def norm(vector):
    return math.sqrt(dot(vector, vector))


def unit(vector):
    length = norm(vector)
    return tuple(v / length for v in vector)


def mean(vectors):
    return tuple(sum(values) / len(vectors) for values in zip(*vectors))


def solve(matrix, values):
    """Returns the solution of a square system, or None when it has none."""
    size = len(values)
    rows = [list(row) + [value] for row, value in zip(matrix, values)]
    for i in range(size):
        pivot = max(range(i, size), key=lambda k: abs(rows[k][i]))
        rows[i], rows[pivot] = rows[pivot], rows[i]
        if abs(rows[i][i]) < 1e-12:
            return None
        for k in range(size):
            if k != i:
                factor = rows[k][i] / rows[i][i]
                rows[k] = [a - factor * b for a, b in zip(rows[k], rows[i])]
    return [rows[i][size] / rows[i][i] for i in range(size)]


def slopes_of(gaps, values):
    """Returns how each gap moves with each value, a list per value."""
    step = 1e-5
    here = gaps(values)
    slopes = []
    for i in range(len(values)):
        moved = list(values)
        moved[i] += step
        slopes.append([(b - a) / step for a, b in zip(here, gaps(moved))])
    return slopes


def least_squares(gaps, values):
    """Returns the values that bring the gaps closest to zero (Gauss-Newton), or None."""
    values = list(values)
    for _ in range(10):
        slopes = slopes_of(gaps, values)
        here = gaps(values)
        change = solve([[dot(a, b) for b in slopes] for a in slopes], [-dot(s, here) for s in slopes])
        if change is None:
            return None
        values = [v + c for v, c in zip(values, change)]
        if max(abs(c) for c in change) < 1e-8:
            break
    return values


def read(text):
    """Returns the samples of a record. A line cut has no end of line, and is not one of them.

    Where lines were lost, the board turned at the mean of the rates before and after."""
    samples = []
    last = None
    rate_before = None
    for line in text.splitlines(keepends=True):
        match = LINE.search(line) if line.endswith("\n") else None
        if match is None:
            continue
        *numbers, no_field = match.groups()
        time, count, *counts = (int(value) for value in numbers if value is not None)
        step = 0.0 if last is None else (time - last) / 1e6
        last = time
        rate = tuple(c / 1e4 for c in counts[0:3])
        hole = max(step - count * SAMPLE, 0.0)
        half = 0.5 * hole / step if step > 0 else 0.0
        filled = tuple(r + half * (b - r) for r, b in zip(rate, rate_before or rate))
        rate_before = rate
        samples.append(
            Sample(
                time / 1e6,
                step,
                hole,
                filled,
                tuple(c / 1e3 for c in counts[3:6]),
                no_field or tuple(c / 1e2 for c in counts[6:9]),
            )
        )
    return samples


def read_file(path):
    # The end of a line is \n on RTT: \r alone does not cut one.
    return read(Path(path).read_bytes().decode(errors="replace").replace("\r", ""))


def still_parts(samples, rest, most_rate, tremor=STILL_TREMOR):
    """Returns the parts of the record where the board does not move, as (first, end)."""

    def is_still(k):
        around = samples[max(k - STILL_LINES, 0) : k + STILL_LINES + 1]
        rate = mean([s.rate for s in around])
        acceleration = mean([s.acceleration for s in around])
        return math.dist(rate, rest) < most_rate and all(
            math.dist(s.rate, rate) < tremor
            and math.dist(s.acceleration, acceleration) < STILL_ACCELERATION
            for s in around
        )

    parts = []
    first = None
    for k in range(len(samples) + 1):
        if k < len(samples) and is_still(k):
            first = k if first is None else first
        elif first is not None:
            if samples[k - 1].time - samples[first].time >= STILL_TIME:
                parts.append((first, k))
            first = None
    return parts


def start_of(samples):
    """Returns the still part at the start, or None: later, the board was moved to it. It is on the
    ground, where no hand trembles."""
    parts = still_parts(samples, (0.0, 0.0, 0.0), 3 * STILL_RATE, tremor=START_TREMOR)
    if not parts:
        return None
    first, end = parts[0]
    while samples[end - 1].time - samples[first].time > START_USED:
        end -= 1
    if (
        samples[first].time - samples[0].time > START_BEFORE
        or samples[end - 1].time - samples[first].time < START_TIME
    ):
        return None
    still = samples[first:end]
    ends = (
        [s for s in still if s.time - still[0].time < 1],
        [s for s in still if still[-1].time - s.time < 1],
    )
    if math.dist(*(mean([s.acceleration for s in lines]) for lines in ends)) > START_DRIFT:
        return None
    return first, end


def face_of(acceleration):
    """Returns the axis that points up and its sign, or None when the board is on no face."""
    axis = max(range(3), key=lambda i: abs(acceleration[i]))
    if abs(acceleration[axis]) < FACE_COS * norm(acceleration):
        return None
    return axis, 1 if acceleration[axis] > 0 else -1


def carried(up, spans, offset, scale):
    """Returns up as the board sees it after it turned, by its gyroscope."""
    for step, rate in spans:
        turn = [(r - o) * s * step for r, o, s in zip(rate, offset, scale)]
        angle = norm(turn)
        if angle < 1e-9:
            continue
        x, y, z = (-t / angle for t in turn)
        cos, sin = math.cos(angle), math.sin(angle)
        along = (x * up[0] + y * up[1] + z * up[2]) * (1 - cos)
        up = (
            up[0] * cos + (y * up[2] - z * up[1]) * sin + x * along,
            up[1] * cos + (z * up[0] - x * up[2]) * sin + y * along,
            up[2] * cos + (x * up[1] - y * up[0]) * sin + z * along,
        )
    return up


def accelerometer(accelerations):
    """Returns what brings the norm of each still part to that of the gravity, or None."""

    def gaps(values):
        correction = Correction(values[:3], values[3:])
        return [norm(correction.of(a)) - GRAVITY for a in accelerations]

    values = least_squares(gaps, [0.0] * 3 + [1.0] * 3)
    return values and Correction(tuple(values[:3]), tuple(values[3:]))


def gravity_gaps(samples, parts, correction):
    """Returns how far the norm of the gravity is from its own, on each face, the board moving.

    The still parts are left out: the correction was made to be right on them. The median forgets
    what the hand adds."""
    still = {k for first, end in parts for k in range(first, end)}
    gaps = {}
    for k, sample in enumerate(samples):
        acceleration = correction.of(sample.acceleration)
        face = face_of(acceleration)
        if k not in still and face is not None and norm(sample.rate) < FACE_RATE:
            gaps.setdefault(face, []).append(norm(acceleration) / GRAVITY - 1)
    return {f: statistics.median(g) for f, g in gaps.items() if len(g) >= FACE_LINES}


def turns_of(samples, correction, offset):
    """Returns turns taken all along the record: up before, the turn, and up after."""
    turns = []
    for first in range(TURN_AROUND, len(samples) - TURN_LINES - TURN_AROUND, TURN_EVERY):
        last = first + TURN_LINES
        ends = [
            correction.of(
                mean([s.acceleration for s in samples[k - TURN_AROUND : k + TURN_AROUND + 1]])
            )
            for k in (first, last)
        ]
        turn = samples[first + 1 : last + 1]
        if (
            all(abs(norm(end) / GRAVITY - 1) < TURN_GRAVITY for end in ends)
            and all(s.hole < MOST_HOLE for s in samples[first - TURN_AROUND : last + TURN_AROUND + 1])
            and sum(math.dist(s.rate, offset) * s.step for s in turn) > TURN_LEAST
        ):
            turns.append((unit(ends[0]), [(s.step, s.rate) for s in turn], unit(ends[1])))
    return turns


def turn_gaps(turns, offset, scale):
    """Returns, for each turn, up by the gyroscope less up by the accelerometer."""
    return [
        tuple(c - a for c, a in zip(carried(before, turn, offset, scale), after))
        for before, turn, after in turns
    ]


def turns_seen(turns, offset):
    """Returns how far the gravity saw the board turn, in degrees, around each axis: a turn around
    the vertical tells nothing of the scale."""
    if not turns:
        return [0.0] * 3
    slopes = slopes_of(lambda s: [g for gap in turn_gaps(turns, offset, s) for g in gap], [1.0] * 3)
    information = [[dot(a, b) + (1e-6 if a is b else 0.0) for b in slopes] for a in slopes]
    columns = [solve(information, [float(k == i) for k in range(3)]) for i in range(3)]
    return [math.degrees(1 / math.sqrt(column[i])) for i, column in enumerate(columns)]


def gyroscope_scale(turns, offset):
    """Returns the scale, and the median gap left, in degrees."""
    kept = turns
    for _ in range(3):
        scale = least_squares(
            lambda s, kept=kept: [g for gap in turn_gaps(kept, offset, s) for g in gap], [1.0] * 3
        )
        gaps = [norm(gap) for gap in turn_gaps(turns, offset, scale)]
        median = statistics.median(gaps)
        kept = [turn for turn, gap in zip(turns, gaps) if gap <= TURN_OUT * median]
    return tuple(scale), math.degrees(median)


def compass(fields):
    """Returns what brings the fields on a sphere, or None: the ellipsoid along the axes that
    passes closest to them."""
    middle = mean(fields)
    size = max(math.dist(f, middle) for f in fields)
    if size == 0:
        return None
    rows = []
    for field in fields:
        near = [(f - m) / size for f, m in zip(field, middle)]
        rows.append([n * n for n in near] + near)
    columns = list(zip(*rows))
    values = solve([[dot(a, b) for b in columns] for a in columns], [sum(c) for c in columns])
    if values is None or min(values[:3]) <= 0:
        return None
    centre = [-b / (2 * a) for a, b in zip(values[:3], values[3:])]
    level = 1 + sum(a * c * c for a, c in zip(values[:3], centre))
    radii = [math.sqrt(level / a) for a in values[:3]]
    radius = math.prod(radii) ** (1 / 3)
    return Correction(
        tuple(m + c * size for m, c in zip(middle, centre)), tuple(radius / r for r in radii)
    )


def directions_seen(fields):
    """Returns how many of the 8 directions, one per set of signs, the fields point to."""
    counts = {}
    for field in fields:
        if min(abs(f) for f in field) > FIELD_SHARE * norm(field):
            signs = tuple(f > 0 for f in field)
            counts[signs] = counts.get(signs, 0) + 1
    return sum(count >= FIELD_LINES for count in counts.values())


def fields_of(samples):
    """Returns the fields, corrected, their correction, or None, and how many of the 8 directions
    they saw."""
    fields = [s.field for s in samples if not isinstance(s.field, str)]
    correction = compass(fields) if fields else None
    corrected = [] if correction is None else [correction.of(f) for f in fields]
    return corrected, correction, directions_seen([f for f in corrected if norm(f) > LEAST_FIELD])


def calibrate(samples):
    """Returns the corrections, up, the quality, and what is to do again: a list of lines each."""
    problems = []
    quality = []

    lost = sum(s.hole for s in samples)
    whole = samples[-1].time - samples[0].time
    if lost > MOST_LOST * whole:
        problems.append(
            f"check the wires of the J-Link and of the GY-86: {lost:.0f} s of {whole:.0f} are missing"
        )
        return {}, None, quality, problems

    # The start, still on level ground: the offset of the gyroscope, and later where up is.
    start = start_of(samples)
    if start is None:
        problems.append("leave the board still for 5 s at the start, it moved")
        parts = still_parts(samples, (0.0, 0.0, 0.0), 3 * STILL_RATE)
        rate_offset = (0.0, 0.0, 0.0)
    else:
        rate_offset = mean([s.rate for s in samples[start[0] : start[1]]])
        parts = still_parts(samples, rate_offset, STILL_RATE)
        if norm(rate_offset) > MOST_RATE_OFFSET:
            problems.append(
                f"leave the board still at the start: it turned at {math.degrees(norm(rate_offset)):.1f} deg/s"
            )

    # The six faces: the accelerometer.
    accelerations = [mean([s.acceleration for s in samples[a:b]]) for a, b in parts]
    shown = {face_of(a) for a in accelerations}
    missing = [name for face, name in FACES.items() if face not in shown]
    problems += [f"hold the board still for 3 s with {name}, it was not seen" for name in missing]
    acceleration = Correction()
    if not missing:
        found = accelerometer(accelerations)
        if found is None:
            problems.append("hold the board still on each of its six faces, they do not agree")
        else:
            acceleration = found
            gaps = gravity_gaps(samples, parts, found)
            face = max(gaps, key=lambda f: abs(gaps[f]), default=None)
            gap = 0.0 if face is None else 100 * abs(gaps[face])
            quality.append(
                f"accelerometer: the gravity within {gap:.1f} % on {len(gaps)} faces, seen in the hand"
            )
            if gap > 100 * MOST_GRAVITY_GAP:
                problems.append(
                    f"hold the board more still with {FACES[face]}, the gravity is {gap:.1f} % off "
                    "there; at the end, turn it around itself, not at arm's length"
                )

    # The turns, all along: the scale of the gyroscope. They need the start, for its offset, and the
    # faces, for the gravity.
    rate_scale = (1.0, 1.0, 1.0)
    if start is not None and not missing:
        turns = turns_of(samples, acceleration, rate_offset)
        little = [
            name
            for name, seen in zip(AXES, turns_seen(turns, rate_offset))
            if seen < LEAST_TURN
        ]
        problems += [f"turn the board more around {name} at the end" for name in little]
        if not little:
            rate_scale, gap = gyroscope_scale(turns, rate_offset)
            quality.append(f"gyroscope: the gravity within {gap:.1f} deg after {len(turns)} turns")
            if gap > MOST_TURN_GAP:
                problems.append(
                    f"turn the board more slowly, the gyroscope is {gap:.0f} deg off after 2 s"
                )

    # Every direction: the compass.
    corrected, field, seen = fields_of(samples)
    unread = [s.field for s in samples if isinstance(s.field, str)]
    if unread.count("lost") > MOST_UNREAD:
        field = None
        problems.append("check the wires of the GY-86: its compass does not answer")
    elif unread.count("none") > MOST_UNREAD:
        field = None
        problems.append(COMPASS_OVERFLOWS)
    elif seen < 8:
        field = None
        problems.append(
            "turn the board longer in every direction, upside down too: the compass saw "
            f"{seen} of 8"
        )
    else:
        lengths = [norm(f) for f in corrected]
        length = sum(lengths) / len(lengths)
        spread = math.sqrt(sum((n - length) ** 2 for n in lengths) / len(lengths)) / length
        quality.append(f"compass: a field of {length:.1f} uT, within {100 * spread:.1f} %")
        if not EARTH_FIELD[0] <= length <= EARTH_FIELD[1]:
            quality.append("  WARNING: that of the Earth is 25 to 65 uT, something changes it")
        if spread > MOST_FIELD_SPREAD:
            problems.append(
                f"go away from metal, magnets and currents: the field changed by {100 * spread:.1f} %. "
                "The same elsewhere: it is iron on the drone, move the GY-86 away from it"
            )

    up = (0.0, 0.0, 1.0)
    if start is not None:
        raw = mean([s.acceleration for s in samples[start[0] : start[1]]])
        up = unit(acceleration.of(raw))
        tilt = math.degrees(math.acos(min(max(abs(u) for u in up), 1.0)))
        face = face_of(up)
        quality.append(
            f"level: {tilt:.1f} deg between the board and the ground at the start, with "
            f"{FACES[face] if face else 'no face up'}"
        )
        if tilt > MOST_TILT:
            problems.append(f"start on level ground, the board was tilted by {tilt:.0f} deg")

    corrections = {
        "gyroscope": Correction(rate_offset, rate_scale),
        "accelerometer": acceleration,
        "compass": field or Correction(),
    }
    for name, correction in corrections.items():
        if not all(SCALES[0] <= s <= SCALES[1] for s in correction.scale):
            scales = ", ".join(f"{s:.2f}" for s in correction.scale)
            problems.append(f"do the record again: the scales of the {name} are {scales}")
    return corrections, up, quality, problems


class RecordError(Exception):
    """The record cannot be good any more; its text says what to do."""


class Record:
    """A record that is being written."""

    def __init__(self, path, silence=None):
        """silence: the most to wait for a line, in seconds, in the place of the usual times."""
        self.path = path
        self.first_line = FIRST_LINE if silence is None else silence
        self.silence = SILENCE if silence is None else silence
        self.written = []
        self.samples = []  # the ones looked at so far

    def more(self):
        """Waits for some more lines, and adds them to the samples."""
        waited = 0.0
        while len(self.written) < len(self.samples) + GUIDE_LINES:
            if waited > (self.silence if self.samples else self.first_line):
                raise RecordError("The board tells nothing more: check its wires and the J-Link.")
            if waited > 0:
                time.sleep(0.1)
            waited += 0.1
            self.written = read_file(self.path)
        self.samples = self.written[: len(self.samples) + GUIDE_LINES]
        if sum(s.field == "lost" for s in self.samples) > MOST_UNREAD:
            raise RecordError("The compass of the GY-86 does not answer: check its wires.")
        if sum(s.field == "none" for s in self.samples) > MOST_UNREAD:
            raise RecordError(COMPASS_OVERFLOWS)

    def duration(self):
        return self.samples[-1].time - self.samples[0].time if self.samples else 0.0


def next_face(record, rest, last, say):
    """Waits until the board is held still on another face than the last one, and returns it. Says
    why when it does not come."""
    told = len(record.samples)
    while True:
        record.more()
        held = record.samples[-GUIDE_HOLD:]
        face = face_of(mean([s.acceleration for s in held]))
        is_still = still_parts(held, rest, STILL_RATE) == [(0, len(held))]
        if is_still and face not in (None, last):
            return face
        if len(record.samples) - told > GUIDE_HINT:
            told = len(record.samples)
            if not is_still:
                say("      Not seen yet: hold it still, against something.")
            elif face is None:
                say("      It is between two faces: turn it on to one.")


def guide(record, say):
    """Says each gesture once the one before is seen. Returns whether the record went to its end."""
    try:
        say("\a1. Do not touch the drone.")
        while record.duration() < GUIDE_START:
            record.more()
        start = start_of(record.samples)
        still = [] if start is None else record.samples[start[0] : start[1]]
        if not still or still[-1].time - still[0].time < START_USED - 0.1:
            raise RecordError("Leave the drone still at the start, it moved: run the script again.")
        rest = mean([s.rate for s in still])
        last = face_of(mean([s.acceleration for s in still]))

        say(
            "\a2. Show each face up, against something, and hold it still until the beep, in any order."
        )
        left = [face for face in FACES if face != last]
        while left:
            asked = left[0]
            say(f"   {FACES[asked]}")
            last = next_face(record, rest, last, say)
            while last not in left:
                say(f"      This is {FACES[last]}, already seen.")
                last = next_face(record, rest, last, say)
            left.remove(last)
            say("\a      Seen." if last == asked else f"\a      Seen, {FACES[last]}.")

        say("3. Turn it slowly in every direction, upside down too, until the beep.")
        parts = still_parts(record.samples, rest, STILL_RATE)
        faces = [mean([s.acceleration for s in record.samples[a:b]]) for a, b in parts]
        correction = accelerometer(faces) or Correction()
        began = record.duration()
        most = 0
        asked = None
        while True:
            for _ in range(3):
                record.more()
            _, _, seen = fields_of(record.samples)
            if seen > most:
                most = seen
                say(f"   The compass saw {seen} of 8 directions.")
            turned = record.duration() - began
            if turned > GUIDE_TURNS[1]:
                break
            if seen == 8 and turned > GUIDE_TURNS[0]:
                turns = turns_seen(turns_of(record.samples, correction, rest), rest)
                least = min(range(3), key=lambda i: turns[i])
                if turns[least] >= LEAST_TURN:
                    break
                if asked != least:
                    asked = least
                    say(f"   Turn it more around {AXES[least]}.")
        say("\aDone.")
    except RecordError as error:
        say(f"\aERROR: {error}")
        return False
    return True


def cpp(vector, digits):
    return "{" + ", ".join(f".{n} = {v:.{digits}f}F" for n, v in zip("xyz", vector)) + "}"


def main():
    arguments = sys.argv[1:]
    is_guide = arguments[:1] == ["--guide"]
    if len(arguments) != (2 if is_guide else 1):
        print("usage: python3 -I scripts/imu_calibration.py [--guide] <record>", file=sys.stderr)
        return 1
    if is_guide:
        return 0 if guide(Record(arguments[1]), lambda text: print(text, flush=True)) else 1
    samples = read_file(arguments[0])
    if len(samples) <= 2 * STILL_LINES:
        print("no measure in the record: is the GY-86 plugged in?", file=sys.stderr)
        return 1

    corrections, up, quality, problems = calibrate(samples)
    print(f"{len(samples)} lines over {samples[-1].time - samples[0].time:.0f} s")
    for line in quality:
        print(line)
    if problems:
        print("No calibration from this record:", file=sys.stderr)
        for problem in problems:
            print(f"- {problem}", file=sys.stderr)
        return 1

    print(f"\n    // Found on {datetime.date.today().isoformat()}.")
    for name, correction in corrections.items():
        opening = f"    .{name} = {{"
        print(f"{opening}.offset = {cpp(correction.offset, 4)},")
        print(f"{' ' * len(opening)}.scale = {cpp(correction.scale, 4)}}},")
    print(f"    .up = Vector3{cpp(up, 4)},")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
