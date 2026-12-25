# Flight sequences <!-- omit from toc -->

Read by: anyone who writes or plays a flight sequence, a file of stick moves that a simulated drone
flies with nobody at the radio, or who reads what was recorded of it.
Changed: when the format of the file changes, how it is played or what is kept of it, or when a
sequence is added or removed, after the owner's approval.

## Table of contents <!-- omit from toc -->

- [The file](#the-file)
- [The sequences](#the-sequences)
- [Play](#play)
- [What a run holds](#what-a-run-holds)
- [Two runs of one sequence](#two-runs-of-one-sequence)
- [In the CI](#in-the-ci)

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
| `ramp`     | step           | `true` or `false`, `false` when not written.                                |

The sticks and the switch have the signs and the ranges of the
[commands of `rc`](../../cpp/lib/rc/include/rc/models/rc_commands.hpp). They are turned into
channels in µs, rounded to 1 µs, so the scaling of `rc` runs as with a radio. The other channels
stay at 1000 µs.

**The values.** A step sets its values at its start, and a value not written keeps that of the
step before. Before the first step: sticks at the center, throttle at 0, switch off.

**Ramps.** With `ramp: true`, the sticks and the throttle go to their values in a straight line,
over the step, from those of the step before. The switch still moves at the start of the step.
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

| Sequence        | What it is there to judge                                                                  |
| --------------- | ------------------------------------------------------------------------------------------ |
| `arming`        | Which moves of the arm switch arm the drone on the ground, and which are refused.          |
| `cut-and-rearm` | The same switch in the air, and what the shock with the ground leaves.                     |
| `hover`         | How far the estimate drifts with no stick moved, and the drone with it.                    |
| `rate-steps`    | How fast each axis reaches a rate from a hover, how far past it goes, and how it stops.    |
| `rate-ramps`    | Whether the rate follows a stick that moves slowly, with no jump and no lag.               |
| `flips`         | What turns at the largest rate leave on the estimated tilt, and for how long.              |
| `fast-forward`  | Turns at about 10 m/s, against those from a hover.                                         |

The flight is in acro: nothing holds the height, the place or the tilt. The lengths and the
throttles were found by trying, for the drone to stay short of the
[gates](../architecture/components/sim.md#the-drone-and-the-world) in front of its start, and, but
for `arming` and `cut-and-rearm`, above the ground until it is cut. They hold for the model of the
drone and the settings of the control that they were tried with: a change of either flies the same
file elsewhere.

## Play

In the devcontainer, from anywhere in the repository:

```sh
scripts/play.sh [<sequence>...]
```

It builds what it needs, then plays the sequences named, or all those of
[`cpp/sequences/`](../../cpp/sequences) without a name, one after the other: `hover` is
`cpp/sequences/hover.yaml`. The flights are in real time, and need neither a display nor a radio.

- **Each sequence has its own Gazebo**, paused until the telemetry of the drone is configured: the
  whole flight is recorded, from the first step. The noise of the sensors has the same seed in every
  run, so two runs of a sequence start from the same instant with the same noise.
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
run, `seed`, and `sequences`, with these values for each sequence begun, `null` when not known:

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

On one machine, two runs of the same commit record the same flight, to the last digit, from the
first row to the end of the last step. The noise has one seed, Gazebo and the drone wait for each
other at [each step](../architecture/components/sim.md#the-step), and the beat of the scripted radio
is on the logical clock.

Measured on the laptop on 2026-12-25, on commit `e6e4072`: every sequence played, then all of them
again, each at 0.97 to 0.99 of the real time. Until the end of the last step of each, the two runs
have the same 117 054 rows, with the same text in every column: 100 % of the samples of `sim`, of
`attitude` and of `imu` are equal, and the largest gap of each of their groups is 0. Until then, the
logs of the drone give the same steps and the same changes, at the same simulated times.

After the last step, the two files may not end at the same row. The program goes on for 1 s of real
time, in which Gazebo does not always make as many steps: the ends were up to 0.1 s apart, and the
last row may hold a part of its groups only. Two runs are so compared up to the line `over` of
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
