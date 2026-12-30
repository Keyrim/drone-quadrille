# led <!-- omit from toc -->

Read by: anyone who gives a LED something to show, who changes the flashes, or who ports `led` to a
node.
Changed: when the realisation of `led` changes, after the owner's approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
- [Variants](#variants)
- [Inside](#inside)
  - [The sequences](#the-sequences)
  - [The active object](#the-active-object)
- [Debt](#debt)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)

## Code

[`cpp/lib/led`](../../../cpp/lib/led): a LED, and the [sequences](#the-sequences) of flashes played
on it. A sequence has no meaning here: it is named by its shape.

A component uses it through `LedManager`
([led_manager.hpp](../../../cpp/lib/led/include/led/services/led_manager.hpp)). `play()` gives the
sequence to play from now on, from its beginning, until another is given; the one that plays
already goes on. It is called from any thread, and never waits. `init()` puts the LED out, and
returns `true`: nothing in it can fail.

## Variants

`LedManager` is the same on every node, and is tested on the laptop. What lights the LED is behind
`AbsLedBackend`
([abs_led_backend.hpp](../../../cpp/lib/led/include/led/services/abs_led_backend.hpp)): one call to
take hold of it, one to light it or put it out.

On the flight controller board, `GpioLedBackend`
([gpio_led_backend.hpp](../../../cpp/lib/led/include/led/stm32f405/gpio_led_backend.hpp)) drives
one of the two pins that have a [LED](../../hardware/hardware.md#flight-controller-board), given
by the program: a push-pull output, high to light it. The LED is off from `start()`.

The test program of `led` is `led-board-check`, on the board, described in
[tests](../../process/tests.md#manual-tests).

## Inside

### The sequences

`LedSequence` ([led_sequence.hpp](../../../cpp/lib/led/include/led/types/led_sequence.hpp)): groups
of one to four flashes, with a pause after each group, or fast flashes with no group. The times are
in [led_timings.hpp](../../../cpp/lib/led/include/led/constants/led_timings.hpp). They are chosen
for the eye: flashes slow enough to be counted, a pause long enough to see where the count starts,
and fast flashes that no one takes for a group.

A flash is two steps, on then off, and the last off of a group is its pause. One timer of the
system clock, started again at each step, times them all: a late step makes the next ones late,
which the eye does not see.

### The active object

`led` runs in the thread of an active object of `act_ao`, which the program owns, and starts once
`init()` succeeded: the manager is given it as an `act::ao::AbsActiveObject<LedEvent>`, of which it
is the handler, as [baro](baro.md#the-active-object). The events, `LedEvent`
([led_event.hpp](../../../cpp/lib/led/include/led/types/led_event.hpp)), are a `std::variant`: a
change of sequence, and a step that has ended.

`play()` keeps the sequence asked last apart from the queue, and posts one change at most: however
often it is called, the last sequence is the one that plays. The call of the timer posts the number
of its start, so that the end of a step of the sequence before is dropped.

The object holds `LedManager::QUEUE_CAPACITY` events: every one that can wait, even when its thread
is late by whole steps. So the queue never refuses one: a refusal is an assertion, which would stop
the node, and the drone with it.

## Debt

None.

## Rules not followed

None.

## Risks

- A sequence that starts in the middle of another may be miscounted once: the next group is right.
- The LED of the flight controller board takes more from its pin than
  [ST allows](../../hardware/hardware.md#flight-controller-board): the pin may weaken in time, and
  the LED with it. So the flashes are short, and no sequence is a steady light. The other LED of
  the board has the same limit.
- Sequences given faster than a group lasts cannot be read.
