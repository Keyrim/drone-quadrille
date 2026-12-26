# Flight sequences <!-- omit from toc -->

Read by: anyone who writes or plays a flight sequence, a file of stick moves that a simulated drone
flies with nobody at the radio, or who analyses what was recorded of it.
Changed: when the format of the file changes, how it is played, what is kept of it or how it is
analysed, or when a sequence is added or removed, after the owner's approval.

## Table of contents <!-- omit from toc -->

- [The file](#the-file)
- [The sequences](#the-sequences)
- [Play](#play)
- [What a run holds](#what-a-run-holds)
- [Two runs of one sequence](#two-runs-of-one-sequence)
- [In the CI](#in-the-ci)
- [The analysis](#the-analysis)
  - [What to compare](#what-to-compare)
  - [What to know of the files](#what-to-know-of-the-files)
  - [The gaps of the estimate](#the-gaps-of-the-estimate)
  - [The report](#the-report)

## The file

A sequence is one YAML file, played by the
[scripted radio](../architecture/components/rc.md#the-scripted-radio): a list of steps, played one
after the other.

```yaml
about: Steps of roll from a hover, each way, at three rates.
expect: >
  Arms at once. Each step turns around X only. The estimated tilt follows the exact one.
steps:
  - {name: waits, ms: 1000}
  - {name: arms, ms: 500, arm: true}
  - {name: climbs, ms: 1400, throttle: 0.30}
  - {name: slows down, ms: 1600, throttle: 0}
  - {name: hovers, ms: 300, throttle: 0.143}
  - {name: rolls right, ms: 400, roll: 0.52}
  - {name: releases, ms: 300, roll: 0}
  - {name: throttle up slowly, ms: 2000, throttle: 0.25, ramp: true}
  - {name: disarms, ms: 1000, arm: false}
```

| Key        | Where          | Value                                                                       |
| ---------- | -------------- | --------------------------------------------------------------------------- |
| `about`    | top, required  | What the sequence does, for who reads it.                                   |
| `expect`   | top            | How the drone should fly it, for who judges. Nothing evaluates it.          |
| `steps`    | top, required  | The list of the steps, one at least.                                        |
| `name`     | step, required | What the step does.                                                         |
| `ms`       | step, required | Its length on the logical clock, in ms: a whole number above 0, in 32 bits. |
| `roll`     | step           | The roll stick, from -1 to 1.                                               |
| `pitch`    | step           | The pitch stick, from -1 to 1.                                              |
| `yaw`      | step           | The yaw stick, from -1 to 1.                                                |
| `throttle` | step           | The throttle stick, from 0 to 1.                                            |
| `arm`      | step           | The arm switch, `true` or `false`.                                          |
| `mode`     | step           | The mode switch, `acro` or `angle`.                                         |
| `ramp`     | step           | `true` or `false`, `false` when not written.                                |

The sticks and the switches have the signs and the ranges of the
[commands of `rc`](../../cpp/lib/rc/include/rc/models/rc_commands.hpp). They are turned into
channels in µs, rounded to 1 µs, so the scaling of `rc` runs as with a radio. The other channels
stay at 1000 µs.

**The values.** A step sets its values at its start, and a value not written keeps that of the
step before. Before the first step: sticks at the center, throttle at 0, arm switch off, mode switch
on acro.

**Ramps.** With `ramp: true`, the sticks and the throttle go to their values in a straight line,
over the step, from those of the step before. The switches still move at the start of the step.
`ramp` holds for its step only.

**Short steps.** A step shorter than a beat of the
[scripted radio](../architecture/components/rc.md#the-scripted-radio) may never be sent. One whose
length is not a whole number of beats may last up to a beat more or less: a turn and the one back
have lengths in whole beats, or the drone may stay leaning.

**Refusals.** A file is refused as a whole, with its line and the reason: not YAML, a second
document, an unknown key or a key written twice, a required key missing, a value of the wrong
kind or out of its range, no step.

## The sequences

They are in [`cpp/sequences/`](../../cpp/sequences). Each file says what the pilot does, `about`,
and what to expect of the drone, `expect`; what each one is for:

| Sequence         | What it is there to judge                                                               |
| ---------------- | --------------------------------------------------------------------------------------- |
| `arming`         | Which moves of the arm switch arm the drone on the ground, and which are refused.       |
| `cut-and-rearm`  | The same switch in the air, and what the shock with the ground leaves.                  |
| `hover`          | How far the estimate drifts with no stick moved, and the drone with it.                 |
| `rate-steps`     | How fast each axis reaches a rate from a hover, how far past it goes, and how it stops. |
| `rate-ramps`     | Whether the rate follows a stick that moves slowly, with no jump and no lag.            |
| `flips`          | What turns at the largest rate leave on the estimated tilt, and for how long.           |
| `fast-forward`   | Turns at 12 to 16 m/s, against those from a hover.                                      |
| `lean-and-level` | The estimated tilt when the drone levels after a long lean.                             |
| `zigzag`         | The same after quick changes of side, where the thrust averages to the gravity.         |
| `angle-steps`    | In angle, how fast the drone takes a lean, and levels, and that the mode stays.         |
| `angle-turns`    | In angle, whether the lean holds while the nose turns, and the drift once level.        |

The two `angle-` fly in angle, the others in acro: nothing holds the height or the place in either,
nor the tilt in acro. The lengths and the throttles were found by trying, for the drone to stay
short of the [gates](../architecture/components/sim.md#the-drone-and-the-world) in front of its
start, and, but for `arming` and `cut-and-rearm`, above the ground until it is cut. They hold for
the model of the drone and the settings of the control that they were tried with: a change of either
flies the same file elsewhere.

`lean-and-level`, `zigzag` and the two `angle-` wait for 15 s on the ground before they arm, as a
real drone does: the estimate has the time to learn the offset of the gyroscope. The others arm
after 1 s.

## Play

In the devcontainer, from anywhere in the repository:

```sh
scripts/play.sh [--filter simple|kalman] [<sequence>...]
```

It builds what it needs, then plays the sequences named, or all those of
[`cpp/sequences/`](../../cpp/sequences) without a name, one after the other: `hover` is
`cpp/sequences/hover.yaml`. The flights are in real time, and need neither a display nor a radio.

- **Each sequence has its own Gazebo**, paused until the telemetry of the drone is configured: the
  whole flight is recorded, from the first step. The noise of the sensors has the same seed in every
  run, so two runs of a sequence start from the same instant with the same noise.
- **One filter flies, the other one is observed**: `--filter` says which of the two
  [filters of attitude](../architecture/components/attitude.md#the-filter) flies, `simple`
  without it. The angles of the other one are recorded too.
- **Every group is recorded at its natural rate**, but the counters of `datalink`: the rates are in
  [telemetry-sequences.yaml](../../cpp/config/telemetry-sequences.yaml). The
  [exact state](../architecture/components/sim.md#the-exact-state) and the attitude estimated are so
  on the same rows.
- **It starts alone**: it refuses to start while a Gazebo, a `backend` or a simulated flight
  controller runs, and names it. A drone sends its telemetry to the first `backend` it hears.
- **Ctrl-C** stops the three programs, and leaves the sequences already played as they are.

A sequence is *played* when `flight-controller-scripted` goes to the end of its last step and its
telemetry does too, whatever became of the drone: a drone that crashed, or never armed, flew its
sequence. A sequence not played does not stop the next ones. The script exits with 0 when each one
was played, with 1 otherwise.

## What a run holds

The last line of the script is the folder of the run, `logs/sequences/<date>-<commit>/`, its date in
UTC, which git ignores:

| File                       | What it holds                                                                                                                                                       |
| -------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `run.json`                 | What was played, and how it went, below. Written again after each sequence.                                                                                         |
| `<sequence>/sequence.yaml` | The file as it was played.                                                                                                                                          |
| `<sequence>/telemetry.csv` | The [telemetry](setup.md#logs) of the drone, about 250 KB for each second. Its time 0 is the start of Gazebo.                                                       |
| `<sequence>/backend.log`   | The [log](../architecture/components/diag.md#the-log-of-the-ground) of every node. Of a `backend` that ended before its stop, also its console and its exit status. |
| `<sequence>/drone.log`     | The console of `flight-controller-scripted`: a line at the start of each step, its second time being that of the rows of telemetry.                                 |
| `<sequence>/gazebo.log`    | The errors of Gazebo; empty without one.                                                                                                                            |

A file is missing when the sequence ended before the program that writes it had started.

`run.json` tells what the code was: `commit`, the one played, and `is_modified`, whether that commit
does not hold all of it: a file that git tracks had changes not committed, or a file under `cpp/`, a
new sequence for instance, was neither tracked nor ignored. `branch_commit` and `base_commit` are
those of `QUADRILLE_BRANCH_COMMIT` and `QUADRILLE_BASE_COMMIT`, for a run that plays the merge of a
branch in its base; without these variables, they are `commit`. Then come `date`, the start of the
run, `seed`, `filter`, the one that flew, and `sequences`, with these values for each sequence
begun, `null` when not known:

| Value              | What it is                                                                                                                                                                                                                                    |
| ------------------ | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `is_played`        | Whether it was played to its end.                                                                                                                                                                                                             |
| `reason`           | Why it was not, below; empty when it was.                                                                                                                                                                                                     |
| `length_s`         | The length of its steps, together.                                                                                                                                                                                                            |
| `samples_lost`     | The samples that the drone counted as lost, the sum of the column `lost`.                                                                                                                                                                     |
| `real_time_factor` | The simulated time flown over the real time it took. Gazebo waits for the drone, so a slow machine gives less than 1, and the same simulated times. Not known when the `backend` ended before its stop: the drone flew on after the last row. |

| Reason                                     | What happened                                                                                                                                                                               |
| ------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `Gazebo did not start`                     | It ended, or loaded no world in time: `gazebo.log`.                                                                                                                                         |
| `Gazebo stopped`                           | It ended during the flight. The drone may be the cause, by a [spin too fast](../architecture/components/sim.md#risks).                                                                      |
| `not ready after <n> s`                    | The drone did not log that it is ready: `drone.log`.                                                                                                                                        |
| `the program ended with status <n>`        | `flight-controller-scripted` failed: `drone.log` says why. A status above 128 is 128 plus the number of the signal that ended it.                                                           |
| `not over after <n> s`                     | The flight took far more real time than its length: `real_time_factor` tells a slow machine from a program that is stuck.                                                                   |
| `no telemetry`                             | The `backend` wrote no row of this drone: `backend.log`.                                                                                                                                    |
| `the telemetry ends at <a> s of <b> s`     | The end of the flight is not recorded: `backend.log`.                                                                                                                                       |
| `line <n> of the telemetry cannot be read` | The CSV file is damaged at this line.                                                                                                                                                       |
| `<program> does not stop`                  | A part of it survived even SIGKILL. Written after the reason before it, if there is one. The next sequences are played only if no Gazebo, `backend` or simulated flight controller is left. |
| `interrupted`                              | A signal ended the script, Ctrl-C for instance. The sequences after it are not in `run.json`.                                                                                               |

## Two runs of one sequence

Three things are there for two runs of the same code to be the same flight: the noise has one seed,
Gazebo and the drone wait for each other at
[each step](../architecture/components/sim.md#the-step), and the beat of the scripted radio is on
the logical clock.

Measured on 2026-12-25, on commit `e6e4072`, on one laptop that was not loaded: the seven sequences
of then, without `lean-and-level` and `zigzag`, were played, then played again, each at 0.97 to
0.99 of the real time. From the first row to the end of the last step of each, the two runs had the
same 117 054 rows, with the same text in every column: 100 % of the samples of `sim`, of `attitude`
and of `imu` were equal, and the largest gap of each of their groups was 0. The logs of the drone
gave the same steps and the same changes, at the same simulated times. A run on another machine
gave these rows too: that [of the CI](#in-the-ci). A loaded machine was not tried.

After the last step, the two files did not always end at the same row, up to 0.1 s apart, and the
last row could hold a part of its groups only: the program goes on for 1 s of real time, in which
Gazebo does not always make as many steps. Two runs are so compared up to the line `over` of
`drone.log`.

## In the CI

The job `sequences` of [ci.yml](../../.github/workflows/ci.yml) plays every sequence with
`scripts/play.sh`, on each push to `main`, on each run started by hand, and on a pull request that
touches the code of `cpp/` or what builds and plays it: the paths of the area `cpp` there. It fails
when a sequence was not played.

Its run of the sequences is the artifact `sequences-<commit>-<attempt>` of the CI run, kept
90 days, uploaded when a sequence was not played too. `<commit>` is that of the branch, in full:
the head of the pull request, or else the commit pushed. `<attempt>` is the number of the attempt
of the CI run, 1 at first.

```sh
gh run download <run> -n sequences-<commit>-<attempt>
```

It gives the folder of the run, `<date>-<commit>/`, as [above](#what-a-run-holds), where this is
run.

On a pull request, what is played is the merge of the branch in its base, which GitHub makes: the
`commit` of `run.json`, and of the name of the folder, is that merge. `branch_commit` is the head
of the branch, the one in the name of the artifact, and `base_commit` the commit of the base that
GitHub gives with the pull request. Anywhere else, the three are the same.

The runner has no graphics card and no display: Gazebo runs all the same, and `gazebo.log` stays
empty. Measured on 2026-12-25, on a pull request, `branch_commit` `f5a4752`:

- the seven sequences of then were played, with no sample lost, at 0.97 to 0.98 of the real time;
- the job took 4 min, of which a bit under 3 for `scripts/play.sh`. The two sequences added since
  last 71 s more, of simulated time;
- the artifact was 4.1 MB, 31 MB once unpacked;
- up to the line `over`, the telemetry had the same rows as
  [that of the laptop](#two-runs-of-one-sequence), with the same text in every column, and the logs
  of the drone gave the same events at the same simulated times. The two commits played, `e6e4072`
  on the laptop and the merge of `f5a4752`, differ by a doc only.

## The analysis

Nothing grades how the drone flew. An agent given the [folder of a run](#what-a-run-holds) judges by
itself, and writes `report.md` there, its curves beside it as image files. No limit is written here:
`expect` and the docs of [flight](../architecture/components/flight.md),
[attitude](../architecture/components/attitude.md) and [sim](../architecture/components/sim.md) say
what the drone should do, and the risks of these docs what is already known to go wrong.

```sh
python3 -m venv logs/venv && logs/venv/bin/pip install numpy matplotlib
```

Git ignores all of `logs/`. An analysis changes no file of the repository: its scripts are thrown
away.

### What to compare

| To judge       | The columns                                                                                                                                                                                                                                                                         |
| -------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| The logic      | `flight.state` and `rc.commands`, with the lines of `flight` in `drone.log`.                                                                                                                                                                                                        |
| The estimation | `attitude.angles` against `sim.angles`, by [the gaps below](#the-gaps-of-the-estimate), and `attitude.observed.angles`, those of the [filter observed](../architecture/components/attitude.md#the-filter), the same way; `attitude.rate` less `sim.rate`, axis by axis.             |
| The control    | `sim.rate` against `attitude.setpoint`; `attitude.thrusts` against `IDLE_THRUST` and `MOTOR_CAP`, their limits in [control_settings.hpp](../../cpp/lib/attitude/include/attitude/constants/control_settings.hpp). In angle, `attitude.angles` against `attitude.wanted.angles` too. |

The angles are in degrees, but the rates and the setpoint in rad/s. The rate that a stick asks for
is on [its curve](../architecture/components/flight.md#the-sticks), and the lean in angle is in
proportion. In angle, `attitude.setpoint` holds the rates that the
[angle loop](../architecture/components/attitude.md#the-angle-loop) asks for.

### What to know of the files

- **The steps.** A step starts at its line `sequence: step` of `drone.log`, whose second time is the
  `time` of the rows, not at the sum of the lengths: it waits for a
  [beat](../architecture/components/rc.md#the-scripted-radio) of the radio. The row of that time has
  the new setpoint if the drone is armed. Disarmed, the last one stays: the control is not judged.
- **The empty cells.** `attitude`, `sim`, `imu.gyro` and `imu.accel` have a value in each row, 1 ms
  apart. The other groups are slower, at the rates of the lines `telemetry: config` of `drone.log`.
- **The two ends.** The drone first falls a few mm to the ground, and `attitude` has no value before
  its line `ready`, at 0.1 s. After the line `over`, there is nothing to judge.
- **The samples lost.** `lost` counts those that the drone dropped. Those that the `backend` dropped
  are only in its own lines `telemetry` of `backend.log`. None is missing when the columns at
  1000 Hz have a value at each ms from `ready` to `over`.
- **Two warnings that mean nothing.** `udp: a block was not sent` and `udp: a broadcast was not
  sent`, after `over`: the program closes its link as it ends.

### The gaps of the estimate

They are taken between two orientations, never between two angles: the heading goes from 360 to 0,
and the roll and the heading jump when the nose passes the vertical. With the
[angles](../architecture/concepts.md#axes) of one row:

```python
def orientation(roll, pitch, heading):
    """The matrix that turns a vector from the axes of the drone to those of the room."""
    # Nose up is negative around Y, and the heading is clockwise from the north, which is Y.
    x, y, z = np.radians([roll, -pitch, 90 - heading])
    around_x = np.array([[1, 0, 0], [0, np.cos(x), -np.sin(x)], [0, np.sin(x), np.cos(x)]])
    around_y = np.array([[np.cos(y), 0, np.sin(y)], [0, 1, 0], [-np.sin(y), 0, np.cos(y)]])
    around_z = np.array([[np.cos(z), -np.sin(z), 0], [np.sin(z), np.cos(z), 0], [0, 0, 1]])
    return around_z @ around_y @ around_x


def gaps(estimated, exact):
    """The gap of the tilt, between the two verticals, then that of the heading, once these are
    brought together: positive when the estimate is clockwise of the exact one. In degrees."""
    turn = estimated @ exact.T
    tilt = np.arccos(np.clip(turn[2, 2], -1, 1))
    heading = np.arctan2(turn[0, 1] - turn[1, 0], turn[0, 0] + turn[1, 1])
    return np.degrees(tilt), np.degrees(heading)
```

To check a script, turn the exact orientation of one row by the `sim.rate` of each row after it, for
1 ms, in the axes of the drone. From `ready` to the cut of `flips`, on commit `e6e4072`, it stays
within 0.03° of the one of `sim.angles`. The vertical alone does not show a wrong heading.

### The report

It starts with what was played: `commit`, `is_modified`, `date`, the samples lost, the sequences not
played and why. Then a short table of what looks wrong: what, in which sequence and time window, and
whether the docs already say it. Then, for each sequence, five parts in this order:

| Part                     | What it holds                                                                                                                                                          |
| ------------------------ | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| The logic                | What happened at each step, with the times: armed, refused and why, disarmed and why. Against `expect` and the doc of `flight`.                                        |
| The estimation           | The gaps of the tilt and of the heading: typical, by which statistic; largest, and when; how long to come back, under which threshold. The gap of the rate.            |
| The control              | For each move of the sticks: the time to reach the rate, how far past it, what is left at the end, how much the other axes turn, and whether a thrust is at its limit. |
| What looks wrong         | Each with its figures and a curve.                                                                                                                                     |
| What could not be judged | And why.                                                                                                                                                               |

Each figure comes with its time window and its column. A cause is told as supposed until the
recording or the code shows it. For two reports to compare, the time to reach a rate is to 90 % of
the way for good, and how far past it is a share of the way, from the rate asked before to the one
asked, as in [`flight-sim-check`](tests.md#levels). Both are taken on `sim.rate`; that check reads
the rate that `attitude` gives, which differs a little.

**Two folders.** The report, in the folder of the later one, compares them. It starts with their
commits, and with whether each `sequence.yaml` is the same but for its comments: one that
differs elsewhere is another flight. Two runs of the same code were
[the same flight](#two-runs-of-one-sequence) on the two machines tried: a difference is then
supposed to come from the code. For `git diff`, take their `branch_commit` and
`base_commit`: the `commit` of a pull request is a merge that a clone does not hold. None of them
holds all of the code when `is_modified` is true.
