# hmi <!-- omit from toc -->

Read by: the pilot who reads the LED of the drone; anyone who changes what the drone shows by
itself, or who gives `hmi` to a program.
Changed: when the realisation of `hmi` changes, after the owner's approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
- [What the LED says](#what-the-led-says)
- [Variants](#variants)
- [Inside](#inside)
- [Debt](#debt)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)

## Code

[`cpp/lib/hmi`](../../../cpp/lib/hmi): what the drone shows by itself, with no ground: its state, on
its LED.

`HmiManager` ([hmi_manager.hpp](../../../cpp/lib/hmi/include/hmi/services/hmi_manager.hpp)) is a
[listener of flight](flight.md#what-the-listener-is-told), made with the `LedManager` of
[led](led.md). It gives `led` the sequence of each state that `flight` tells.

## What the LED says

| The LED                      | The drone                                                                                                            |
| ---------------------------- | -------------------------------------------------------------------------------------------------------------------- |
| One flash, a pause           | Ready: the arm switch arms it.                                                                                       |
| Two flashes, a pause         | No radio: nothing is received.                                                                                       |
| Three flashes, a pause       | The attitude is not ready: the IMU is starting, or lost.                                                             |
| Four flashes, a pause        | The pilot has something to put right: the arm switch is already on, the throttle is not low, or the drone is tilted. |
| Fast flashes, no pause       | Armed: the motors turn, or are about to.                                                                             |
| No flash, off or steadily on | The program did not start, or is stuck.                                                                              |

When several conditions are missing, the LED says the first one, in this order: the radio, the
attitude, then what the pilot puts right.

"Ready" says that [flight](flight.md#the-arming) would release the motors. It does not say that the
ESC is powered.

## Variants

None: `HmiManager` is the same on every node.

## Inside

`hmi` has no thread. It is called in the thread that tells the state, that of `flight`, and only asks
`led` for a sequence, which never waits. `ledSequenceOf()`
([led_sequence_of.hpp](../../../cpp/lib/hmi/include/hmi/utilities/led_sequence_of.hpp)) is the table
above; a state or a condition added to `flight` does not compile until it has its sequence.

## Debt

- The battery is not shown. TBD: from which voltage; blocked by the thresholds of
  [power](power.md).

## Rules not followed

None.

## Risks

- The LED flashes in a thread of its own: a loop of `attitude` that is stuck, but leaves the
  processor to the others, does not stop it. No flash means a program that is stuck; flashes do not
  prove that all of it runs.
- At the edge of a condition, such as a throttle around its limit, the state changes faster than a group
  of flashes lasts, and cannot be read.
- One flash and fast flashes are told apart by the pause only: by someone who sees the LED for less
  than a second, not at all.
