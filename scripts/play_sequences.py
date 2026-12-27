"""Plays flight sequences in Gazebo, one after the other, and leaves a folder for the run.

Usage: python3 -I scripts/play_sequences.py [--filter simple|kalman] [<limits>] [<sequence>...]

A sequence is a file of cpp/sequences/, named without its extension; without a name, all of them are
played. For each one, it starts Gazebo, paused, then the backend, then flight-controller-scripted,
lets Gazebo go once the drone is ready, and stops the three once the flight is over. They must be
built. docs/process/sequences.md says what the folder of a run holds.

Exits 0 when each sequence was played to its end, 1 otherwise. The last line it prints is the folder
of the run. However it ends, it stops what it started, and nothing else.

It refuses to start beside a Gazebo, a backend or a simulated flight controller: a drone sends its
telemetry to the first backend it hears.
"""

import argparse
import contextlib
import datetime
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SEQUENCES = ROOT / "cpp/sequences"
RUNS = ROOT / "logs/sequences"
RATES = ROOT / "cpp/config/telemetry-sequences.yaml"
WORLD = ROOT / "cpp/lib/sim/gazebo/flight.sdf"
PLUGINS = ROOT / "cpp/build/linux/lib/sim"
BACKEND = ROOT / "cpp/build/linux/app/backend/backend"
DRONE = ROOT / "cpp/build/linux/app/flight-controller/scripted/flight-controller-scripted"

SEED = 1  # of the noise of the sensors: the same for every run, to compare them
FILTERS = ("simple", "kalman")  # of attitude: one flies, the other one is observed
CONTROL = "/world/flight/control"  # the service that lets Gazebo go, there once the world is loaded
RIVALS = "^gz-sim-|^backend$|^flight-controll$"  # Linux cuts the name of a program at 15 characters
SLOWEST = 5  # s of real time, the most for each second of a sequence
CALL_LIMIT = 10  # s, of a call to Gazebo: more than its own --timeout, and the start of gz
PERIOD = 0.05  # s, between two looks at what is waited for

# The lines read in the console of flight-controller-scripted, each after its two times. Nothing else
# is read there: the name of a step is free text. The end of a line tells that it is whole.
IDENTITY = re.compile(r"^\S+ \S+ INFO flight-controller-scripted started, identity ([0-9a-f]{16})\n", re.M)
READY = re.compile(r"^\S+ \S+ INFO sequence: ready: \d+ steps, (\d+) ms\n", re.M)


class NotPlayed(Exception):
    """Says why a sequence was not played."""


class NotStopped(Exception):
    """Says which program goes on after its stop."""


@dataclass
class Flight:
    """What is known of a flight, None until it is."""

    reason: str = ""  # why it was not played
    length: float | None = None  # s, of its sequence
    is_let_go: bool = False  # whether Gazebo confirmed that it goes
    real_time: float | None = None  # s, from Gazebo let go to the end of the program
    backend: "Program | None" = None


class Program:
    """A program in a session of its own, which the Ctrl-C of the terminal does not reach.

    It is stopped with everything it started, its process group: gz starts children that a signal to
    gz alone leaves behind.
    """

    def __init__(self, arguments, console, environment):
        self._process = subprocess.Popen(
            [str(argument) for argument in arguments],
            stdin=subprocess.DEVNULL,
            stdout=console,
            stderr=subprocess.STDOUT,
            env=environment,
            start_new_session=True,
        )
        self.early_status = None  # its status() when it had ended before its stop

    def status(self):
        """Its exit status, 128 plus the signal that ended it, or None while it runs."""
        # Not reaped before stop(): until then, no other program can get the number of its group.
        end = os.waitid(os.P_PID, self._process.pid, os.WEXITED | os.WNOHANG | os.WNOWAIT)
        if end is None:
            return None
        return end.si_status if end.si_code == os.CLD_EXITED else 128 + end.si_status

    def has_ended(self):
        return self.status() is not None

    def stop(self, limit):
        """Stops its group, even when the program itself has ended: SIGINT, then SIGKILL after a limit.

        Raises NotStopped when a part of it is still there after the same limit.
        """
        self.early_status = self.status()
        for number in (signal.SIGINT, signal.SIGKILL):
            # A Ctrl-C may end a program that starts before it leaves the group of this script: it
            # then has no group of its own.
            with contextlib.suppress(ProcessLookupError):
                os.killpg(self._process.pid, number)
            deadline = time.monotonic() + limit
            while self._is_group_alive():
                if time.monotonic() > deadline:
                    break
                time.sleep(PERIOD)
            else:
                self._process.wait()
                return
        raise NotStopped(f"{Path(self._process.args[0]).name} does not stop")

    def _is_group_alive(self):
        # In /proc, and not by a signal 0, which also reaches the zombies: in a container whose first
        # process waits for no child, those of a program that ended stay for ever.
        for stat in Path("/proc").glob("[0-9]*/stat"):
            with contextlib.suppress(OSError):  # ended meanwhile
                # The name of the program, in parentheses, may hold anything: what follows it is read.
                state, _, group = stat.read_text(errors="replace").rpartition(")")[2].split()[:3]
                if int(group) == self._process.pid and state not in "ZX":
                    return True
        return False


class Player:
    """Plays sequences, until interrupt() is called."""

    def __init__(self, run_folder, flying, limits):
        self.is_interrupted = False
        self.is_all_stopped = True  # what it started for the flights that are over
        self._run_folder = run_folder
        self._filter = flying
        self._limits = limits
        plugins = filter(None, (str(PLUGINS), os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH")))
        self._environment = dict(
            os.environ,
            GZ_PARTITION=f"quadrille-play-{os.getpid()}",
            GZ_SIM_SYSTEM_PLUGIN_PATH=":".join(plugins),
            GZ_SIM_RESOURCE_PATH=str(WORLD.parent),
        )
        # The same flight with a display and without. Gazebo makes the onboard view of the drone, which
        # nobody looks at here: with no display, it does so in headless mode by itself.
        self._environment.pop("DISPLAY", None)

    def interrupt(self, _number, _frame):
        """Handles a signal: the next wait of a flight ends it.

        It raises nothing, so no signal comes between the start of a program and the record of what
        stops it, nor cuts a stop short, be it the second one.
        """
        self.is_interrupted = True

    def play(self, name):
        """Plays a sequence and fills its folder. Returns its entry of run.json."""
        folder = self._run_folder / name
        (folder / "ground").mkdir(parents=True)
        shutil.copy(SEQUENCES / f"{name}.yaml", folder / "sequence.yaml")
        flight = Flight()
        try:
            # Stops what was started, the last one first, whatever ends the flight.
            with contextlib.ExitStack() as stops:
                try:
                    self._fly(folder, stops, flight)
                except NotPlayed as why:
                    flight.reason = str(why)
        except NotStopped as why:
            self.is_all_stopped = False
            flight.reason = f"{flight.reason}; {why}" if flight.reason else str(why)
        early_status = flight.backend.early_status if flight.backend else None
        name_ground_files(folder, early_status)

        ends_at = samples_lost = None
        try:
            ends_at, samples_lost = read_telemetry(folder / "telemetry.csv")
        except NotPlayed as why:
            flight.reason = flight.reason or str(why)
        if not flight.reason:
            if ends_at is None:
                flight.reason = "no telemetry"
            # The first step of the sequence starts 7 ms after Gazebo, at the first beat of the
            # radio: this leaves the last row a margin of 7 ms before the end of the last step. No
            # more is needed: the program goes on for 1 s, and its telemetry with it.
            elif ends_at < flight.length:
                flight.reason = f"the telemetry ends at {round(ends_at, 3)} s of {flight.length} s"
        # The simulated time flown, which is the time of the last row as Gazebo starts from 0, over the
        # real time it took: from just before the first call that lets Gazebo go to the end of the
        # program. It is low by the time that this call takes to reach Gazebo, about 0.3 s, or more
        # when it has to be made again, and by the last records, 0.1 s at most, which are not sent
        # when the program ends. Without an answer to this call, the real time is not known; nor is the
        # time flown when the backend ended first: the drone may have flown on after the last row.
        is_timed = ends_at is not None and flight.real_time and early_status is None
        return {
            "is_played": not flight.reason,
            "reason": flight.reason,
            "length_s": flight.length,
            "samples_lost": samples_lost,
            "real_time_factor": round(ends_at / flight.real_time, 2) if is_timed else None,
        }

    def _fly(self, folder, stops, flight):
        """Flies a sequence. Raises NotPlayed when the drone does not go to its end."""

        def start(arguments, console):
            with open(folder / console, "wb") as file:
                program = Program(arguments, file, self._environment)
            stops.callback(program.stop, self._limits.stop_limit)
            return program

        def is_over():
            return drone.has_ended() or gazebo.has_ended()

        start_limit = self._limits.start_limit
        gazebo = start(["gz", "sim", "-s", "--seed", SEED, WORLD], "gazebo.log")
        is_up = self._wait(lambda: gazebo.has_ended() or self._has_world(), start_limit)
        if not is_up or gazebo.has_ended():
            raise NotPlayed("Gazebo did not start")

        flight.backend = start([BACKEND, folder / "ground", RATES], "ground/console.log")
        drone = start([DRONE, folder / "sequence.yaml", "--filter", self._filter], "drone.log")
        if not self._wait(lambda: is_over() or find(READY, folder / "drone.log"), start_limit):
            raise NotPlayed(f"not ready after {start_limit:g} s")
        length = find(READY, folder / "drone.log")
        if length is None:
            raise NotPlayed(self._why_over(gazebo, drone))
        flight.length = int(length) / 1000

        limit = self._limits.flight_margin + SLOWEST * flight.length
        let_go_at = time.monotonic()
        self._wait(lambda: is_over() or self._let_go(flight), limit)
        is_ended = self._wait(is_over, let_go_at + limit - time.monotonic())
        if flight.is_let_go:
            flight.real_time = time.monotonic() - let_go_at
        if not is_ended:
            raise NotPlayed(f"not over after {limit:g} s")
        if drone.status() != 0:
            raise NotPlayed(self._why_over(gazebo, drone))

    def _wait(self, condition, limit):
        """Waits for a condition. Returns whether it came within a limit, in seconds."""
        deadline = time.monotonic() + limit
        while True:
            if self.is_interrupted:
                raise NotPlayed("interrupted")
            if condition():
                return True
            if time.monotonic() > deadline:
                return False
            time.sleep(PERIOD)

    def _why_over(self, gazebo, drone):
        """Tells which one ended by itself, Gazebo or the drone."""
        # The drone ends with Gazebo, and may be seen first.
        self._wait(lambda: gazebo.has_ended() and drone.has_ended(), self._limits.stop_limit)
        return "Gazebo stopped" if gazebo.has_ended() else f"the program ended with status {drone.status()}"

    def _has_world(self):
        return CONTROL in self._call_gazebo("-l").splitlines()

    def _let_go(self, flight):
        types = ("--reqtype", "gz.msgs.WorldControl", "--reptype", "gz.msgs.Boolean")
        answer = self._call_gazebo("-s", CONTROL, *types, "--timeout", 2000, "--req", "pause: false")
        flight.is_let_go = "data: true" in answer.splitlines()
        return flight.is_let_go

    def _call_gazebo(self, *arguments):
        """Returns what gz service prints, all that came within CALL_LIMIT."""
        with tempfile.TemporaryFile() as answer:
            call = Program(["gz", "service", *arguments], answer, self._environment)
            try:
                self._wait(call.has_ended, CALL_LIMIT)
            finally:
                call.stop(self._limits.stop_limit)
            answer.seek(0)
            return answer.read().decode(errors="replace")


def find(line, console):
    """Returns the value of the first line of this kind in a console, None without one."""
    match = line.search(console.read_text(errors="replace")) if console.exists() else None
    return match and match[1]


def name_ground_files(folder, early_status):
    """Gives the files of the backend their names in a run. Drops those of the other drones it heard.

    early_status is that of a backend that ended before its stop, None for another one.
    """
    ground = folder / "ground"
    identity = find(IDENTITY, folder / "drone.log")
    for telemetry in ground.glob(f"telemetry-*-{identity}-*.csv"):
        telemetry.rename(folder / "telemetry.csv")
    # Its console repeats its own lines of its log file, but for its last words when it crashes, and
    # is all there is when it could not make one.
    console = ground / "console.log"
    log = next(ground.glob("backend-*.log"), console)
    if log.exists():
        log.rename(folder / "backend.log")
    if early_status is not None:
        with open(folder / "backend.log", "a") as file:
            if console.exists():
                file.write(f"\nThe console of the backend:\n{console.read_text(errors='replace')}")
            file.write(f"\nThe backend ended before its stop, with status {early_status}.\n")
    shutil.rmtree(ground)


def read_telemetry(path):
    """Returns the latest time of a CSV file, in seconds, and the samples lost; two None without a row.

    Raises NotPlayed when a row is not one.
    """
    ends_at = samples_lost = None
    if path.exists():
        with open(path, errors="replace") as file:
            next(file, None)
            for number, line in enumerate(file, 2):
                if not line.endswith("\n"):  # the last one, cut by the end of a backend that is killed
                    break
                try:
                    row_time, _, lost = line.split(",", 3)[:3]
                    ends_at = max(ends_at or 0, float(row_time))
                    samples_lost = (samples_lost or 0) + int(lost or 0)
                except ValueError:
                    raise NotPlayed(f"line {number} of the telemetry cannot be read") from None
    return ends_at, samples_lost


def write_run(folder, run):
    """Writes run.json in one go: a script that is killed leaves the one before, or the new one."""
    new = folder / "run.json.new"
    new.write_text(json.dumps(run, indent=2) + "\n")
    new.replace(folder / "run.json")


def git(*arguments):
    process = subprocess.run(["git", "-C", str(ROOT), *arguments], stdout=subprocess.PIPE, text=True)
    if process.returncode != 0:
        sys.exit(f"ERROR: git {arguments[0]} failed")
    return process.stdout.strip()


def is_modified():
    """Whether the commit does not hold the code played: a file changed, or a new one under cpp/."""
    changed = git("status", "--porcelain", "--untracked-files=no")
    return bool(changed or git("ls-files", "--others", "--exclude-standard", "--", "cpp"))


def find_rivals():
    """Returns a line for each program that a flight cannot be played beside."""
    process = subprocess.run(["pgrep", "-l", RIVALS], stdout=subprocess.PIPE, text=True)
    if process.returncode > 1:
        sys.exit("ERROR: pgrep failed")
    rivals = [line.split(maxsplit=1) for line in process.stdout.splitlines()]
    return "\n".join(f"ERROR: {name} already runs, process {pid}: stop it first" for pid, name in rivals)


class Parser(argparse.ArgumentParser):
    def error(self, message):
        self.print_usage(sys.stderr)
        sys.exit(f"ERROR: {message}")


def read_arguments():
    parser = Parser(formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parser.add_argument("sequences", nargs="*", metavar="sequence", help="its name; all of them without one")
    parser.add_argument("--filter", choices=FILTERS, default=FILTERS[0], help="of attitude, the one that flies")
    limits = parser.add_argument_group("limits, in seconds of real time")
    limits.add_argument("--start-limit", type=float, default=30, help="for Gazebo to start, then for the drone")
    limits.add_argument("--flight-margin", type=float, default=10, help=f"added to {SLOWEST} times the sequence")
    limits.add_argument("--stop-limit", type=float, default=5, help="for a program to end, before SIGKILL")
    arguments = parser.parse_args()

    known = sorted(path.stem for path in SEQUENCES.glob("*.yaml"))
    unknown = [name for name in arguments.sequences if name not in known]
    if not known:
        sys.exit(f"ERROR: no sequence in {SEQUENCES}")
    if unknown:
        sys.exit(f"ERROR: no sequence {', '.join(unknown)} in {SEQUENCES}, which holds: {', '.join(known)}")
    arguments.sequences = list(dict.fromkeys(arguments.sequences)) or known
    return arguments


def main():
    arguments = read_arguments()
    if rivals := find_rivals():
        sys.exit(rivals)
    commit = git("rev-parse", "HEAD")
    now = datetime.datetime.now(datetime.timezone.utc)
    run = {
        "commit": commit,
        "branch_commit": os.environ.get("QUADRILLE_BRANCH_COMMIT") or commit,
        "base_commit": os.environ.get("QUADRILLE_BASE_COMMIT") or commit,
        "is_modified": is_modified(),
        "date": f"{now:%Y-%m-%dT%H:%M:%SZ}",
        "seed": SEED,
        "filter": arguments.filter,
        "sequences": {},
    }
    # In UTC too, for the runs of the CI and of the laptop to be in order.
    folder = RUNS / f"{now:%Y-%m-%d-%H%M%S}-{commit[:7]}"
    folder.mkdir(parents=True)
    write_run(folder, run)

    player = Player(folder, arguments.filter, arguments)
    for number in (signal.SIGINT, signal.SIGQUIT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(number, player.interrupt)
    for name in arguments.sequences:
        if player.is_interrupted:
            print(f"ERROR: interrupted before {name}", file=sys.stderr)
            break
        # One that does not stop may leave the place free: a call to Gazebo, for instance.
        if not player.is_all_stopped and (rivals := find_rivals()):
            print(f"{rivals}\nERROR: {name} is not played beside it", file=sys.stderr)
            break
        print(f"{name}: starts", flush=True)
        entry = run["sequences"][name] = player.play(name)
        write_run(folder, run)
        if entry["is_played"]:
            lost, factor = entry["samples_lost"], entry["real_time_factor"] or "not known"
            print(f"{name}: played, {lost} samples lost, real-time factor {factor}", flush=True)
        else:
            print(f"ERROR: {name} not played: {entry['reason']}: see {folder / name}", file=sys.stderr)
    print(folder)
    are_played = [run["sequences"].get(name, {}).get("is_played", False) for name in arguments.sequences]
    return 0 if all(are_played) else 1


if __name__ == "__main__":
    sys.exit(main())
