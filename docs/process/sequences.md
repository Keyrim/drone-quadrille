# Flight sequences <!-- omit from toc -->

Read by: anyone who writes a flight sequence, a file of stick moves that a simulated drone flies
with nobody at the radio.
Changed: when the format of the file changes, after the owner's approval.

## Table of contents <!-- omit from toc -->

- [The file](#the-file)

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

**Short steps.** The radio gives a frame every 7 ms
([scripted radio](../architecture/components/rc.md#the-scripted-radio)): a step shorter than
that may never be sent. The values it sets are still kept by the steps after it, and its length
still counts.

**Refusals.** A file is refused as a whole, with its line and the reason: not YAML, a second
document, an unknown key or a key written twice, a required key missing, a value of the wrong
kind or out of its range, no step.
