"""Tests of what scripts/play.sh starts, of what it leaves in the folder of a run, and of how it ends.

Gazebo, its tools, the build, the backend and the simulated drone are fakes: nothing flies.
Run in the devcontainer: python3 -m unittest discover -s scripts/tests
"""

import json
import os
import re
import signal
import subprocess
import sys
import tempfile
import textwrap
import time
import unittest
from pathlib import Path
from unittest import mock

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))
import play_sequences  # noqa: E402 (found by the line above)

BACKEND = "cpp/build/linux/app/backend/backend"
PROGRAM = "cpp/build/linux/app/flight-controller/scripted/flight-controller-scripted"
IDENTITY = "ae065bfadafcf9d0"

FAKE_BUILD = textwrap.dedent(
    """\
    #!/bin/sh
    echo "build $*" >> "$FAKE/events"
    """
)

# The pattern is applied, as the real one does, to the one program that the file `running` names.
FAKE_PGREP = textwrap.dedent(
    """\
    #!/bin/sh
    [ "$1" = -l ] && [ -e "$FAKE/running" ] && grep -qE -- "$2" "$FAKE/running" && echo "4321 $(cat "$FAKE/running")"
    """
)

# FAKE_CHILD gives Gazebo a child that ignores SIGINT. FAKE_ANSWER is what the call that lets it go
# does once it has: `sleep 0.5` answers late, `exit` does not answer.
FAKE_GZ = textwrap.dedent(
    """\
    #!/bin/sh
    case "$*" in
        "sim "*)
            rm -f "$FAKE/let-go" "$FAKE/backend"
            echo "gazebo starts $$ $*" >> "$FAKE/events"
            echo "partition $GZ_PARTITION, display ${DISPLAY-none}"
            trap 'echo "gazebo ends" >> "$FAKE/events"; exit 0' INT
            echo $$ > "$FAKE/gazebo"
            [ -z "$FAKE_CHILD" ] || (trap '' INT; exec sleep 60) &
            while :; do sleep 0.02; done
            ;;
        "service -l") kill -0 "$(cat "$FAKE/gazebo")" && [ -z "$FAKE_NO_WORLD" ] && echo /world/flight/control ;;
        "service -s /world/flight/control --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean"\\
    " --timeout 2000 --req pause: false")
            echo "let go" >> "$FAKE/events"
            touch "$FAKE/let-go"
            eval "$FAKE_ANSWER"
            echo "data: true"
            ;;
        *) exit 1 ;;
    esac
    """
)

# FAKE_OTHER_DRONE makes it hear another drone, whose file is the last one written. FAKE_CRASH makes
# it end once it has started, with one row written.
FAKE_BACKEND = textwrap.dedent(
    f"""\
    #!/bin/sh
    folder=$1
    rm -f "$FAKE/rows"
    stop() {{
        [ ! -e "$FAKE/rows" ] || cp "$FAKE/rows" "$folder/telemetry-10-{IDENTITY}-bb397366.csv"
        [ -z "$FAKE_OTHER_DRONE" ] || echo other > "$folder/telemetry-20-0123456789abcdef-53ece059.csv"
        echo "backend ends" >> "$FAKE/events"
        exit 0
    }}
    trap stop INT
    echo "the log of every node" > "$folder/backend-10.log"
    echo "backend starts $$ $*" >> "$FAKE/events"
    if [ -n "$FAKE_CRASH" ]; then
        printf '%s\\n' time,config,lost,imu.gyro.x 0.500000,1,,0.1 > "$folder/telemetry-10-{IDENTITY}-bb397366.csv"
        echo "backend: its last words" >&2
    fi
    touch "$FAKE/backend"
    [ -z "$FAKE_CRASH" ] || exit 3
    while :; do sleep 0.02; done
    """
)

# The sequence file of a test is a script that it runs: the length, the rows recorded, and what the
# program does once they are. It is ready once the backend has started, as the real one, which waits
# for the configuration of its telemetry.
FAKE_PROGRAM = textwrap.dedent(
    f"""\
    #!/bin/sh
    trap 'echo "program ends" >> "$FAKE/events"' EXIT
    trap 'exit 1' INT
    echo "program starts $$ $*" >> "$FAKE/events"
    . "$1"
    echo "0.001267 0.000000 INFO flight-controller-scripted started, identity {IDENTITY}"
    until [ -e "$FAKE/backend" ]; do sleep 0.02; done
    get_ready
    echo "0.101374 0.000000 INFO sequence: ready: 6 steps, $length ms"
    until [ -e "$FAKE/let-go" ]; do sleep 0.02; done
    echo "0.371683 0.007000 INFO sequence: step 1/6: ready: 1 steps, 1 ms"
    [ -z "$rows" ] || printf '%s\\n' time,config,lost,imu.gyro.x $rows > "$FAKE/rows"
    fly
    """
)


def sequence(fly=":", get_ready=":", length=2000, rows="0.001000,1,,0.1 1.000000,1,3,0.1 1.5,1,2,0.1 2.007000,1,,0.1"):
    return f'length={length}\nrows="{rows}"\nget_ready() {{ {get_ready}; }}\nfly() {{ {fly}; }}\n'


class PlayTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name).resolve()
        self.fake = self.root / "fake"
        self.fake.mkdir()
        self.events_file = self.fake / "events"
        for script in ("play.sh", "play_sequences.py"):
            self.write(f"scripts/{script}", (SCRIPTS / script).read_text())
        self.write("scripts/build.sh", FAKE_BUILD)
        self.write("bin/gz", FAKE_GZ)
        self.write("bin/pgrep", FAKE_PGREP)
        self.write(BACKEND, FAKE_BACKEND)
        self.write(PROGRAM, FAKE_PROGRAM)
        self.write("cpp/config/telemetry-sequences.yaml", "root: 1000\n")
        self.write_sequence("arming")
        self.write_sequence("hover")
        self.git("init", "--quiet")
        self.git("add", ".")
        self.git("-c", "user.name=test", "-c", "user.email=test", "commit", "--quiet", "-m", "test")
        self.commit = self.git("rev-parse", "HEAD").strip()

    def write(self, name, text):
        path = self.root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)
        path.chmod(0o755)

    def write_sequence(self, name, **flight):
        self.write(f"cpp/sequences/{name}.yaml", sequence(**flight))

    def git(self, *arguments):
        env = dict(os.environ, GIT_CONFIG_GLOBAL="/dev/null")
        command = ["git", "-C", str(self.root), *arguments]
        return subprocess.run(command, env=env, check=True, capture_output=True, text=True).stdout

    def start(self, *arguments, **environment):
        """Starts play.sh in a process group of its own, as a terminal does.

        Its limits are long enough for a busy machine: a test that reaches one shortens it.
        """
        limits = ("--start-limit", "20", "--flight-margin", "20", "--stop-limit", "20")
        env = dict(os.environ, PATH=f"{self.root}/bin:{os.environ['PATH']}", DISPLAY=":0", FAKE=str(self.fake))
        for name in ("QUADRILLE_BRANCH_COMMIT", "QUADRILLE_BASE_COMMIT"):
            env.pop(name, None)
        return subprocess.Popen(
            [str(self.root / "scripts/play.sh"), *limits, *arguments],
            env=dict(env, **environment),
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            start_new_session=True,
        )

    def end(self, process):
        """Waits for play.sh to end, and checks that it leaves nothing behind."""
        with process:
            output, errors = process.communicate(timeout=30)
        self.assert_nothing_is_left()
        return process.returncode, output, errors

    def play(self, *arguments, **environment):
        return self.end(self.start(*arguments, **environment))

    def events(self):
        """What the fakes wrote, but the builds."""
        lines = self.events_file.read_text().splitlines()
        return [line for line in lines if not line.startswith("build ")]

    def wait_for(self, event, count=1):
        deadline = time.monotonic() + 20
        while not self.events_file.exists() or self.events().count(event) < count:
            self.assertLess(time.monotonic(), deadline, f"no {event}")
            time.sleep(0.01)

    def assert_nothing_is_left(self):
        """Each fake leads a session, which holds what it started."""
        sessions = [event.split()[2] for event in self.events() if event.split()[1] == "starts"]
        if sessions:
            command = ["ps", "-o", "stat=,args=", "-s", ",".join(sessions)]
            left = subprocess.run(command, capture_output=True, text=True).stdout.splitlines()
            self.assertEqual([line for line in left if not line.startswith("Z")], [])

    def run_folder(self):
        (folder,) = (self.root / "logs/sequences").iterdir()
        return folder

    def read_run(self):
        return json.loads((self.run_folder() / "run.json").read_text())

    def reason(self, name):
        """Why a sequence was not played."""
        entry = self.read_run()["sequences"][name]
        self.assertIs(entry["is_played"], False)
        return entry["reason"]

    def test_plays_each_sequence_in_order(self):
        status, output, errors = self.play("hover", "arming")
        self.assertEqual(status, 0, errors)
        folder = self.run_folder()
        self.assertEqual(output.splitlines()[-1], str(folder))
        self.assertRegex(folder.name, rf"^\d{{4}}-\d\d-\d\d-\d{{6}}-{self.commit[:7]}$")

        targets = ("quadrille-sim-plugin", "backend", "flight-controller-scripted")
        builds = [line for line in self.events_file.read_text().splitlines() if line.startswith("build ")]
        self.assertEqual(builds, [f"build linux {target}" for target in targets])

        events = self.events()
        self.assertEqual(len(events), 14, events)
        for name, flight in (("hover", events[:7]), ("arming", events[7:])):
            self.assertRegex(flight[0], "^gazebo starts ")
            # Started one right after the other, they write in any order: their pids tell it.
            backend, program = sorted(flight[1:3], key=lambda event: int(event.split()[2]))
            rates = self.root / "cpp/config/telemetry-sequences.yaml"
            self.assertRegex(backend, rf"^backend starts \d+ {folder / name}/ground {rates}$")
            self.assertRegex(program, rf"^program starts \d+ {folder / name}/sequence.yaml --filter simple$")
            self.assertEqual(flight[3:], ["let go", "program ends", "backend ends", "gazebo ends"])

            files = {path.name: path.read_text() for path in (folder / name).iterdir()}
            self.assertEqual(
                sorted(files), ["backend.log", "drone.log", "gazebo.log", "sequence.yaml", "telemetry.csv"]
            )
            self.assertEqual(files["sequence.yaml"], sequence())
            self.assertEqual(files["backend.log"], "the log of every node\n")
            self.assertIn("ready: 6 steps, 2000 ms", files["drone.log"])
            self.assertIn("partition ", files["gazebo.log"])
            self.assertIn("2.007000,1,,0.1", files["telemetry.csv"])

        run = self.read_run()
        self.assertRegex(run.pop("date"), r"^\d{4}-\d\d-\d\dT\d\d:\d\d:\d\dZ$")
        self.assertEqual(list(run["sequences"]), ["hover", "arming"])
        for entry in run["sequences"].values():
            self.assertGreater(entry.pop("real_time_factor"), 0)
        played = {"is_played": True, "reason": "", "length_s": 2.0, "samples_lost": 5}
        self.assertEqual(
            run,
            {
                "commit": self.commit,
                "branch_commit": self.commit,
                "base_commit": self.commit,
                "is_modified": False,
                "seed": 1,
                "filter": "simple",
                "sequences": {"hover": played, "arming": played},
            },
        )

    def test_plays_all_of_them_without_a_name(self):
        status, _, errors = self.play()
        self.assertEqual(status, 0, errors)
        self.assertEqual(list(self.read_run()["sequences"]), ["arming", "hover"])

    def test_plays_with_the_filter_asked(self):
        status, _, errors = self.play("--filter", "kalman", "hover")
        self.assertEqual(status, 0, errors)
        (program,) = [event for event in self.events() if event.startswith("program starts ")]
        self.assertRegex(program, rf"^program starts \d+ {self.run_folder()}/hover/sequence.yaml --filter kalman$")
        self.assertEqual(self.read_run()["filter"], "kalman")

    def test_refuses_an_unknown_filter(self):
        status, _, errors = self.play("--filter", "kalmann", "hover")
        self.assertEqual(status, 1)
        self.assertIn("ERROR: ", errors)
        self.assertIn("kalmann", errors)
        self.assertEqual(self.events(), [])
        self.assertFalse((self.root / "logs").exists())

    def test_tells_the_commits_and_the_changes(self):
        self.write("cpp/config/telemetry-sequences.yaml", "root: 500\n")
        commits = {"QUADRILLE_BRANCH_COMMIT": "b" * 40, "QUADRILLE_BASE_COMMIT": "a" * 40}
        status, _, errors = self.play("hover", **commits)
        self.assertEqual(status, 0, errors)
        run = self.read_run()
        self.assertEqual(run["commit"], self.commit)
        self.assertEqual(run["branch_commit"], "b" * 40)
        self.assertEqual(run["base_commit"], "a" * 40)
        self.assertIs(run["is_modified"], True)

    def test_a_file_that_git_does_not_track_is_a_change_under_cpp_only(self):
        self.write("notes.txt", "")
        self.write("cpp/.gitignore", "/build/\n")
        self.git("add", "cpp/.gitignore")
        self.git("-c", "user.name=test", "-c", "user.email=test", "commit", "--quiet", "-m", "ignore")
        self.write("cpp/build/linux/new", "")
        for name, is_modified in (("hover", False), ("draft", True)):
            with self.subTest(name):
                if is_modified:
                    self.write_sequence("draft")
                status, _, errors = self.play(name)
                self.assertEqual(status, 0, errors)
                self.assertIs(self.read_run()["is_modified"], is_modified)
                self.run_folder().rename(self.root / f"run-{name}")

    def test_the_real_time_starts_before_gazebo_goes(self):
        # Its answer comes once the flight is over: 2.007 s were flown in 0.5 s at least.
        status, _, errors = self.play("hover", FAKE_ANSWER="sleep 0.5")
        self.assertEqual(status, 0, errors)
        self.assertLess(self.read_run()["sequences"]["hover"]["real_time_factor"], 4.1)

    def test_the_real_time_is_not_known_without_an_answer(self):
        status, _, errors = self.play("hover", FAKE_ANSWER="exit")
        self.assertEqual(status, 0, errors)
        self.assertIsNone(self.read_run()["sequences"]["hover"]["real_time_factor"])

    def test_gazebo_starts_paused_with_the_seed(self):
        process = self.start("hover")
        status, _, errors = self.end(process)
        self.assertEqual(status, 0, errors)
        arguments = self.events()[0].split()[3:]
        self.assertEqual(arguments[:4], ["sim", "-s", "--seed", "1"])
        self.assertEqual(arguments[-1], str(self.root / "cpp/lib/sim/gazebo/flight.sdf"))
        self.assertNotIn("-r", arguments)
        console = (self.run_folder() / "hover/gazebo.log").read_text()
        self.assertEqual(console, f"partition quadrille-play-{process.pid}, display none\n")

    def test_refuses_beside_a_running_program(self):
        for name in ("gz-sim-server", "backend", "flight-controll"):
            with self.subTest(name):
                (self.fake / "running").write_text(name)
                status, _, errors = self.play("hover")
                self.assertEqual(status, 1)
                self.assertIn(f"ERROR: {name} already runs, process 4321", errors)
                self.assertEqual(self.events(), [])
                self.assertFalse((self.root / "logs").exists())

    def test_refuses_an_unknown_sequence(self):
        status, _, errors = self.play("hover", "hovr")
        self.assertEqual(status, 1)
        self.assertIn("ERROR: no sequence hovr", errors)
        self.assertIn("arming, hover", errors)
        self.assertEqual(self.events(), [])
        self.assertFalse((self.root / "logs").exists())

    def test_refuses_an_unknown_option(self):
        status, _, errors = self.play("--headless")
        self.assertEqual(status, 1)
        self.assertIn("--headless", errors)
        self.assertEqual(self.events(), [])

    def test_a_sequence_not_played_does_not_stop_the_next(self):
        self.write_sequence("arming", get_ready="exit 1")
        status, output, errors = self.play("--stop-limit", "1", "arming", "hover")
        self.assertEqual(status, 1)
        self.assertIn("the program ended with status 1", errors)
        self.assertEqual(output.splitlines()[-1], str(self.run_folder()))
        self.assertEqual(self.reason("arming"), "the program ended with status 1")
        self.assertIsNone(self.read_run()["sequences"]["arming"]["length_s"])
        self.assertIs(self.read_run()["sequences"]["hover"]["is_played"], True)

    def test_gazebo_that_stops_is_a_sequence_not_played(self):
        # The drone is seen to end before Gazebo, or is still there: the reason is the same.
        kill = 'kill -KILL "$(cat "$FAKE/gazebo")"'
        for name, fly in (("before", f"(sleep 0.2; {kill}) & exit 1"), ("after", f"{kill}; sleep 60")):
            with self.subTest(name):
                self.write_sequence("hover", fly=fly)
                status, output, _ = self.play("--stop-limit", "1", "hover")
                self.assertEqual(status, 1)
                folder = Path(output.splitlines()[-1])
                entry = json.loads((folder / "run.json").read_text())["sequences"]["hover"]
                self.assertEqual((entry["is_played"], entry["reason"]), (False, "Gazebo stopped"))
                self.assertIn("2.007000,1,,0.1", (folder / "hover/telemetry.csv").read_text())
                folder.rename(self.root / name)

    def test_gazebo_that_does_not_start(self):
        status, _, _ = self.play("--start-limit", "0.5", "hover", FAKE_NO_WORLD="1")
        self.assertEqual(status, 1)
        self.assertEqual(self.reason("hover"), "Gazebo did not start")

    def test_a_program_that_is_never_ready(self):
        self.write_sequence("hover", get_ready="sleep 60")
        status, _, _ = self.play("--start-limit", "1", "hover")
        self.assertEqual(status, 1)
        self.assertEqual(self.reason("hover"), "not ready after 1 s")

    def test_a_flight_without_telemetry_is_not_played(self):
        self.write_sequence("hover", rows="")
        status, _, _ = self.play("hover")
        self.assertEqual(status, 1)
        self.assertEqual(self.reason("hover"), "no telemetry")

    def test_a_backend_that_ends_before_its_stop(self):
        status, _, _ = self.play("hover", FAKE_CRASH="1")
        self.assertEqual(status, 1)
        self.assertEqual(self.reason("hover"), "the telemetry ends at 0.5 s of 2.0 s")
        # The drone flew on after the last row.
        self.assertIsNone(self.read_run()["sequences"]["hover"]["real_time_factor"])
        log = (self.run_folder() / "hover/backend.log").read_text()
        self.assertRegex(log, r"(?s)^the log of every node\n.*backend: its last words\n.*status 3\b")

    def test_a_telemetry_that_cannot_be_read_does_not_stop_the_next(self):
        self.write_sequence("arming", rows="0.001000,1,,0.1 what,1,,0.1 2.007000,1,,0.1")
        status, output, _ = self.play("arming", "hover")
        self.assertEqual(status, 1)
        self.assertEqual(output.splitlines()[-1], str(self.run_folder()))
        self.assertEqual(self.reason("arming"), "line 3 of the telemetry cannot be read")
        self.assertIs(self.read_run()["sequences"]["hover"]["is_played"], True)

    def test_a_telemetry_cut_short_is_not_played(self):
        # Its last line is cut too: a backend that is killed leaves such a file.
        self.write_sequence("hover", fly=r'printf 1.99 >> "$FAKE/rows"', rows="0.001000,1,,0.1 1.000000,1,3,0.1")
        status, _, _ = self.play("hover")
        self.assertEqual(status, 1)
        self.assertEqual(self.reason("hover"), "the telemetry ends at 1.0 s of 2.0 s")
        self.assertEqual(self.read_run()["sequences"]["hover"]["samples_lost"], 3)

    def test_takes_the_file_of_its_own_drone(self):
        status, _, errors = self.play("hover", FAKE_OTHER_DRONE="1")
        self.assertEqual(status, 0, errors)
        folder = self.run_folder() / "hover"
        self.assertIn("2.007000,1,,0.1", (folder / "telemetry.csv").read_text())
        self.assertFalse((folder / "ground").exists())

    def test_ctrl_c_leaves_nothing_behind(self):
        # A terminal signals the whole group of play.sh, by Ctrl-C or Ctrl-\\, another program play.sh
        # alone.
        ways = (
            (os.killpg, signal.SIGINT),
            (os.kill, signal.SIGINT),
            (os.kill, signal.SIGTERM),
            (os.kill, signal.SIGHUP),
            (os.killpg, signal.SIGQUIT),
        )
        # The drone ends once the second signal is sent.
        stop = """echo "program stops" >> "$FAKE/events"; until [ -e "$FAKE/sent" ]; do sleep 0.02; done; exit 1"""
        self.write_sequence("stays", fly=f"trap '{stop}' INT; sleep 60")
        self.write_sequence("last")
        for send, number in ways:
            with self.subTest(f"{send.__name__} {number.name}"):
                process = self.start("arming", "hover", "stays", "last")
                self.wait_for("let go", 3)
                send(process.pid, number)
                # Once more while it stops them.
                self.wait_for("program stops")
                send(process.pid, number)
                (self.fake / "sent").touch()
                status, output, _ = self.end(process)
                self.assertEqual(status, 1)
                folder = Path(output.splitlines()[-1])
                sequences = json.loads((folder / "run.json").read_text())["sequences"]
                self.assertEqual(
                    {name: (entry["is_played"], entry["reason"]) for name, entry in sequences.items()},
                    {"arming": (True, ""), "hover": (True, ""), "stays": (False, "interrupted")},
                )
                self.assertEqual(self.events()[-3:], ["program ends", "backend ends", "gazebo ends"])
                self.assertTrue((folder / "stays/telemetry.csv").exists())
                folder.rename(self.root / f"{send.__name__}-{number.name}")
                self.events_file.unlink()
                (self.fake / "sent").unlink()

    def test_a_program_that_never_ends_is_stopped(self):
        # Not even by SIGINT.
        self.write_sequence("hover", fly="trap '' INT; sleep 60", length=100)
        status, _, _ = self.play("--flight-margin", "0.5", "--stop-limit", "0.5", "hover")
        self.assertEqual(status, 1)
        self.assertEqual(self.reason("hover"), "not over after 1 s")

    def test_an_error_of_the_script_leaves_nothing_behind(self):
        # The backend of the second sequence cannot be started: its Gazebo runs by then.
        self.write_sequence("arming", fly=f"rm '{self.root / BACKEND}'")
        status, _, errors = self.play("arming", "hover")
        self.assertEqual(status, 1)
        self.assertIn("FileNotFoundError", errors)
        self.assertEqual(self.events()[-1], "gazebo ends")
        self.assertIs(self.read_run()["sequences"]["arming"]["is_played"], True)

    def test_a_program_that_cannot_be_stopped(self):
        # Nothing survives SIGKILL here: the script sends SIGINT again in its place, which the child of
        # Gazebo ignores.
        script = (SCRIPTS / "play_sequences.py").read_text()
        signals = "(signal.SIGINT, signal.SIGKILL)"
        self.assertEqual(script.count(signals), 1)
        self.write("scripts/play_sequences.py", script.replace(signals, "(signal.SIGINT, signal.SIGINT)"))
        # The next sequence is played, but not beside a Gazebo.
        for name, fly, begun in (("next", ":", 2), ("alone", 'echo gz-sim-main > "$FAKE/running"', 1)):
            with self.subTest(name):
                self.write_sequence("arming", fly=fly)
                process = self.start("--stop-limit", "0.3", "arming", "hover", FAKE_CHILD="1")
                with process:
                    output, errors = process.communicate(timeout=30)
                for event in self.events():
                    if event.startswith("gazebo starts "):
                        os.killpg(int(event.split()[2]), signal.SIGKILL)
                self.assertEqual(process.returncode, 1)
                self.assertEqual(output.splitlines()[-1:], [str(self.run_folder())], errors)
                reasons = [entry["reason"] for entry in self.read_run()["sequences"].values()]
                self.assertEqual(reasons, ["gz does not stop"] * begun)
                self.run_folder().rename(self.root / name)
                self.events_file.unlink()

    def test_stops_what_a_program_leaves_behind(self):
        # Gazebo ends at SIGINT, and its child does not.
        status, _, errors = self.play("--stop-limit", "1", "hover", FAKE_CHILD="1")
        self.assertEqual(status, 0, errors)
        self.assertEqual(self.events()[-1], "gazebo ends")


class ProgramTest(unittest.TestCase):
    def test_stops_a_program_that_ended_before_it_led_a_group(self):
        # A Ctrl-C does it, when it comes as a program starts.
        start = subprocess.Popen
        with mock.patch.object(subprocess, "Popen", lambda *a, **k: start(*a, **{**k, "start_new_session": False})):
            program = play_sequences.Program(["false"], subprocess.DEVNULL, None)
        program.stop(limit=5)
        self.assertEqual(program._process.returncode, 1)


if __name__ == "__main__":
    unittest.main()
