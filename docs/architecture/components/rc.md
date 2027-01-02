# rc <!-- omit from toc -->

Read by: anyone who uses the commands of the pilot or the state of the
radio link, who writes the backend of another receiver, or who ports `rc`
to a node.
Changed: when the realisation of `rc` changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
  - [What it gives](#what-it-gives)
  - [The scaling](#the-scaling)
- [Variants](#variants)
- [Inside](#inside)
  - [The beat](#the-beat)
  - [The frames](#the-frames)
  - [The link and its loss](#the-link-and-its-loss)
  - [The USB radio](#the-usb-radio)
  - [The scripted radio](#the-scripted-radio)
  - [The active object](#the-active-object)
  - [The telemetry](#the-telemetry)
  - [The logs](#the-logs)
- [Debt](#debt)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)

## Code

[`cpp/lib/rc`](../../../cpp/lib/rc): the commands of the pilot and the
switches of the radio, from the RC receiver, or on the laptop from the
radio itself or a gamepad, plugged in by USB, or from a script. It is laid
out as [imu](imu.md) and [baro](baro.md).

### What it gives

A component uses `rc` through `RcManager`
([rc_manager.hpp](../../../cpp/lib/rc/include/rc/services/rc_manager.hpp)),
through a listener, `AbsRcListener`
([abs_rc_listener.hpp](../../../cpp/lib/rc/include/rc/services/abs_rc_listener.hpp)).
The manager is given its listeners when it is made, a fixed list, and calls
each in the order of the list: the components that take from `rc`
([logical components](../logical-components.md#diagram)) do not depend on
each other.

The radio tells two things, by two functions of the listener. The sticks are a
measure, of which only the last value counts. The switches and the state of the
link are a state, of which each change counts.

`onRcSticks()` gives the sticks, `RcSticksData`
([rc_sticks_data.hpp](../../../cpp/lib/rc/include/rc/models/rc_sticks_data.hpp)):

- the logical time of the frame: the one when the thread of `rc` takes it;
- the sticks, `RcSticks`
  ([rc_sticks.hpp](../../../cpp/lib/rc/include/rc/models/rc_sticks.hpp)):
  - roll, pitch and yaw, from -1 to 1, 0 in the center, positive with the
    stick to the right, forward, to the right;
  - throttle, from 0, stick down, to 1, stick up;
- the 14 channels as received, in µs, channel 1 first.

`onRcSwitches()` gives the switches, `RcSwitchesData`
([rc_switches_data.hpp](../../../cpp/lib/rc/include/rc/models/rc_switches_data.hpp)):

- the state of the link, `RcState`
  ([rc_state.hpp](../../../cpp/lib/rc/include/rc/types/rc_state.hpp)), as
  [The link and its loss](#the-link-and-its-loss) says;
- the logical time of the frame, or of the change of state;
- the switches, `RcSwitches`
  ([rc_switches.hpp](../../../cpp/lib/rc/include/rc/models/rc_switches.hpp)),
  empty for a change of state:
  - the arm switch: armed or not;
  - the mode switch: angle or acro;
  - whether the throttle is [low](#the-scaling).

For each frame, the sticks are told to every listener, then the switches to
every listener, even when nothing moved since the frame before. A change of
state is told before the frame that made it, by `onRcSwitches()` alone, with no
switches. When a listener is called, and why a call is short, is the contract
of `AbsRcListener`.

`RcManager::init()` returns `true` once its line is started, whatever the
receiver sends. It returns `false` only on what a retry cannot mend: a port
that does not start. The program starts the
[active object](#the-active-object) of `rc` once `init()` succeeded.

### The scaling

The commands, `RcCommands`
([rc_commands.hpp](../../../cpp/lib/rc/include/rc/models/rc_commands.hpp)), are
made from the channels of a frame by `rc::scaling::commandsOf()`
([rc_scaling.hpp](../../../cpp/lib/rc/include/rc/utilities/rc_scaling.hpp)):

- roll, pitch and yaw: (µs − 1500) / 500;
- throttle: (µs − 1000) / 1000;
- each held within its range, as a radio may go past its ends;
- the arm switch armed strictly above 1750 µs: a switch in the center is
  not armed;
- the mode switch in angle strictly above 1750 µs, else in acro: an input
  that is missing reads 1000 µs, so acro, the mode that needs no attitude.

What the [listeners](#what-it-gives) are told is made from these commands, by
`sticksOf()` and `switchesOf()`, beside it. The throttle is low strictly under
its limit.

The two thresholds are halfway between the center and the high end, and not at
the center: a radio does not give it at 1500 µs exactly. The middle of switch B
of the FS-i6S reads 1502 µs over USB
([hardware](../../hardware/hardware.md#rc-receiver-and-fpv-radio)).

No dead band and no expo: they are choices of the flight, not of the
radio. The sticks of a gamepad, which do not come back to their center, have a
[dead zone](#the-usb-radio) before the scaling. The channels, their ends and
the two thresholds are constants of
[rc_constants.hpp](../../../cpp/lib/rc/include/rc/constants/rc_constants.hpp)
until `params` exists ([debt](#debt)):

| Constant                                                           | Value                         | Why                                                                                      |
| ------------------------------------------------------------------ | ----------------------------- | ---------------------------------------------------------------------------------------- |
| `ROLL_CHANNEL`, `PITCH_CHANNEL`, `THROTTLE_CHANNEL`, `YAW_CHANNEL` | 1, 2, 3, 4                    | The order of FlySky by default.                                                          |
| `ARM_CHANNEL`                                                      | 5                             | The arm switch, switch A of the radio.                                                   |
| `MODE_CHANNEL`                                                     | 6                             | The mode switch, switch B of the radio.                                                  |
| `CHANNEL_MIN_US`, `CHANNEL_CENTER_US`, `CHANNEL_MAX_US`            | 1000, 1500, 2000 µs           | The ends of the sticks of the radio, as set.                                             |
| `ARM_THRESHOLD_US`                                                 | 1750 µs, armed strictly above | Over the center: a switch in the center is not armed.                                    |
| `MODE_THRESHOLD_US`                                                | 1750 µs, angle strictly above | Over the center: a switch in the center asks for acro.                                   |
| `THROTTLE_LOW_LIMIT`                                               | 0.05, low strictly under      | The stick down, near its end: a radio may not bring it back to it exactly.               |
| `LOSS_TIMEOUT`                                                     | 200 ms, on the system clock   | The loss timeout of the [failsafe](../../specs/scenarios/failsafe.md#prerequisite-lost). |

The order of the sticks, their signs and the channels of the switches are
checked on the bench ([tests](../../process/tests.md#manual-tests)). A
stick that goes the wrong way is reversed on the radio, as FPV radios are
set, not in `rc`: the settings of the radio that `rc` expects are in
[hardware](../../hardware/hardware.md#rc-receiver-and-fpv-radio).

## Variants

`rc` is made of the layers of [imu](imu.md#variants), so that the receiver
can change with nothing above it changing:

- `RcManager`, generic, built on every node: it knows no receiver and no
  protocol.
- A backend, behind `AbsRcBackend`
  ([abs_rc_backend.hpp](../../../cpp/lib/rc/include/rc/services/abs_rc_backend.hpp)):
  the protocol of one receiver, which turns what its line brings into
  frames, and tells them to its listener, `AbsRcBackendListener`
  ([abs_rc_backend_listener.hpp](../../../cpp/lib/rc/include/rc/services/abs_rc_backend_listener.hpp)).
- An [active object](#the-active-object) and the timer managers of
  [time](time.md), given by the program.

| Backend             | What it is                                                                                                                                                                                                    |
| ------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `IbusBackend`       | The [FS-A8S](../../hardware/hardware.md#rc-receiver-and-fpv-radio) in iBUS, over a port of [uart](uart.md). Portable code.                                                                                    |
| `UsbRadioBackend`   | The [USB radio](#the-usb-radio): the radio of the pilot, or a gamepad, plugged into the laptop, for a simulated drone. Linux only: the library `quadrille-rc-linux`, in the `linux/` folders of `cpp/lib/rc`. |
| `ScriptedRcBackend` | The [scripted radio](#the-scripted-radio): a script in the place of the radio, for a simulated drone. Linux only, in the same library.                                                                        |

On the flight controller board, the program `flight-controller` makes a
`UsartPort` of UART4, at `IbusBackend::BAUD`, with a receive ring of
`IbusBackend::RECEIVE_RING_SIZE` and no send ring: `rc` only listens to the
receiver. It gives that port to `IbusBackend`, and the manager an active
object, whose priority and stack the program sets
([the active object](#the-active-object)). `rc` has no code of its own for
the board: what is not in a `linux/` folder builds on every node, and is
tested on the laptop, over
`FakeUartPort` of [uart](uart.md#variants), `ManualActiveObject` of
`act_ao` and `ManualTimerManager` of `act_timer`.

In simulation, `flight-controller` makes a `UsbRadioBackend` over an `EvdevRadioPort`, or a
`ScriptedRcBackend` in the program that a [file](../../process/sequences.md) flies, and gives the
manager an object that [the steps](sim.md#the-step) run. It makes the backend before the manager,
and calls its `stop()` before it destroys the manager.

[flight](flight.md) is the listener that takes the commands: `flight-controller` gives it to
`rc`, on the board and in simulation.

The test programs of `rc` are `rc-board-check`, on the board, and
`rc-usb-check`, on the laptop with the USB radio. Both are described in
[tests](../../process/tests.md#manual-tests).

## Inside

### The beat

The steps below are those of the receiver. With the
[USB radio](#the-usb-radio) and the [scripted radio](#the-scripted-radio), a
timer gives the beat instead.

1. The DMA writes the bytes of the receiver into the receive ring of the
   port.
2. At the end of each frame the line goes idle, and the interrupt of the
   port tells the backend, which tells the manager: the manager posts that
   bytes came to its active object, unless that waits already. The half
   and the end of the ring do the same.
3. In the thread of the object, the backend takes the bytes and gives each
   valid frame; the manager starts the timer of the loss again, scales the
   frame, and calls the listeners.
4. The call of the timer posts its event, with the number of its start, to
   the same object.

The thread takes the events in the order they came. The call of the timer
first takes the frames of the backend, as bytes that came before it may
still wait behind it in the queue: a frame taken then starts the timer
again, so that the call is dropped. A call of a timer started again since
is dropped too, by `isCurrent()` of `act::timer::Timer`.

### The frames

iBUS has no official specification: `rc` reads it as the decoders of
Betaflight and of ArduPilot do
([context](../../specs/context.md#outside-elements)). The line is at
115200 baud, 8N1, not inverted (`IbusBackend::BAUD`). A frame of 32 bytes
comes about every 7 ms:

| Bytes   | What                                                                                         |
| ------- | -------------------------------------------------------------------------------------------- |
| 0       | `0x20`, the length of the frame.                                                             |
| 1       | `0x40`, a frame of channels.                                                                 |
| 2 to 29 | The 14 channels, 2 bytes each, low byte first. The 12 low bits of each are its width, in µs. |
| 30, 31  | The checksum, low byte first: `0xFFFF` minus the sum of the 30 bytes before it.              |

Some receivers send the channels 15 to 18 in the 4 high bits of the
channels, as Betaflight reads them: `rc` ignores them, as it needs 6 of
the 14.

`IbusDecoder`
([ibus_decoder.hpp](../../../cpp/lib/rc/include/rc/services/ibus_decoder.hpp))
finds the frames in the stream of bytes, whatever the cut of the reads: a
frame split across two reads or across the end of the ring, two frames in
one read, bytes lost on the line. It is pure, and holds the bytes of the
frame being received, one frame at most, in fixed storage. A frame is valid
on its header and its checksum only: its values are held within their
range by the scaling, not checked. A header followed by a wrong checksum is
dropped, and the search for a header starts again after its first byte, so
that a real frame that starts inside it is found.

`IbusBackend`
([ibus_backend.hpp](../../../cpp/lib/rc/include/rc/services/ibus_backend.hpp))
reads the port in the thread of `rc`: `take()` gets the bytes received since its last
call, in place in the ring, feeds them to the decoder, and tells the
manager each valid frame, `onFrame()`, and each frame dropped,
`onFrameDropped()`. Its receive ring holds 4 frames, about 28 ms of the
line: the thread, woken at each frame, takes them well before the DMA
writes over them. So `rc` tells its listeners 4 frames at most in one turn,
`MOST_FRAMES_A_TURN`, by which a listener with a queue sizes it.

`counters()` of the backend gives what it counted since the power-up,
`RcBackendCounters`
([rc_backend_counters.hpp](../../../cpp/lib/rc/include/rc/models/rc_backend_counters.hpp)):

- `validFrames`, the frames with a right checksum;
- `droppedFrames`, the frames with a wrong checksum;
- `skippedBytes`, the bytes outside any checked frame, skipped while a
  header is searched: garbage, or what is left of a frame whose header was
  lost. The bytes of a dropped frame count in `droppedFrames` only;
- `overruns`, `lineErrors` and `laps`, those of the port
  ([uart](uart.md#the-interrupts)).

### The link and its loss

| State       | Lasts                                                                                                     |
| ----------- | --------------------------------------------------------------------------------------------------------- |
| `STARTING`  | From the start until the first valid frame, with no timeout: a radio off from the power-up is not `LOST`. |
| `RECEIVING` | From a valid frame, as long as one comes within `LOSS_TIMEOUT`, all from the same radio.                  |
| `LOST`      | From `LOSS_TIMEOUT` with no valid frame, or from a change of radio, until the next valid frame.           |

The loss timeout is an `act::timer::Timer` on the system clock, as a
timeout on a communication ([concepts](../concepts.md#time)), started again
at each valid frame. When it ends while `RECEIVING`, `rc` is `LOST`:
the listeners are told once, with no switches. The first valid frame after
it makes `rc` `RECEIVING` again. A frame dropped does not start the
timer again: a line that brings only wrong frames is lost too.
`STARTING` is never told: the listeners hear of `rc` at its first frame.

`RECEIVING` also ends at once when the frames to come are of another radio, which the backend
tells by `onSourceChanged()`: only the [USB radio](#the-usb-radio) does. The listeners are told
`LOST`, once, before any frame of the new radio. In any other state, a change of radio does
nothing.

The loss by silence is needed whatever the receiver does when the radio is
off: a receiver unplugged, dead, or whose wire is cut falls silent. With
the failsafe of the radio off on every channel
([hardware](../../hardware/hardware.md#rc-receiver-and-fpv-radio)), the
FS-A8S is expected to fall silent when the radio is off too
([risks](#risks)).

### The USB radio

The radio of the pilot, plugged into the laptop by USB, is a joystick for
Linux, an event device of `/dev/input`, and so is an Xbox gamepad. It takes the
place of the receiver
([ADR-0009](../../decisions/0009-the-radio-read-by-the-simulated-drone.md)):
`UsbRadioBackend`
([usb_radio_backend.hpp](../../../cpp/lib/rc/include/rc/linux/usb_radio_backend.hpp))
gives its frames to the same `RcManager`, over a port, `AbsUsbRadioPort`
([abs_usb_radio_port.hpp](../../../cpp/lib/rc/include/rc/linux/abs_usb_radio_port.hpp)),
which the tests replace. The real port is `EvdevRadioPort`.

**The beat.** A joystick sends an event only when something moves, and a
stick held still must not lose the link. So the backend waits for no event: a
timer of the system clock tells the manager, every 7 ms as iBUS does, that
there is something to take. `take()`, in the thread of `rc`, does the rest:
it reads where each axis and each button is, and gives one frame, when what it
read is true, below. No thread is added. `stop()` ends the beat, and waits for
the call in progress: after it, the manager may be destroyed. Of the counters,
only `validFrames` counts: the kernel gives neither bytes nor a checksum.

**The radios known.** The backend is given a list of profiles, `USB_RADIO_PROFILES`
([usb_radio_profile.hpp](../../../cpp/lib/rc/include/rc/linux/usb_radio_profile.hpp)): the FS-i6S,
then the Xbox gamepad. A profile is the map of a radio, below, and two facts, which say when what
Linux gives of it is true:

| Fact                                                | FS-i6S | Gamepad | Why the gamepad differs                                                                                     |
| --------------------------------------------------- | ------ | ------- | ----------------------------------------------------------------------------------------------------------- |
| It sends while nothing moves: its silence is a loss | Yes    | No      | Still, it sends almost nothing: it would be lost each time it is not moved.                                 |
| It gives no frame before its first report           | Yes    | No      | No input of its map puts a switch on by where it is: only a press does, and none counts before that report. |

So the gamepad gives a frame at each beat from the moment it is taken; only its presses wait for its
first report, below. It is lost once it is unplugged only. A device is the first profile whose map
it fits.

**The radio taken.** While none is held, `take()` looks for one each second, from
the last one plugged in to the first. It takes the first one that:

- the user of the program may open
  ([setup](../../process/setup.md#hardware)): the others are skipped in
  silence;
- looks like a joystick: 5 axes or more, a button of a joystick or of a
  gamepad, nothing that is touched;
- has each input that the map of a profile gives to the sticks and to the arm
  switch: another joystick is refused, rather than flown with a stick that is
  missing. The input of the mode switch is not asked for: a radio without it
  flies in acro;
- declares, for each of its axes to which the map gives a travel, the range on
  which that travel was measured. This tells the FS-i6S from a gamepad, which has
  the same axes, of other ranges: read with the travel of the FS-i6S, a tremor of
  its right stick would be the gesture that arms. It tells an Xbox gamepad from
  that of an Xbox 360 too, whose triggers have another range. An axis with no travel
  in the map may have any range;
- no other program holds.

One radio flies one drone: the port holds it alone, by `EVIOCGRAB` of the
kernel. A second drone takes a second radio, or waits for this one. The kernel
frees the radio when the program ends, even by a crash: there is no file to
clean.

**The last one plugged in.** The radio that flies is the last one plugged in, whatever the
others send. The order is that of the numbers that Linux gives to the input devices, `input35` for
instance, which only go up: `pluggingOf()`
([usb_plugging.hpp](../../../cpp/lib/rc/include/rc/linux/usb_plugging.hpp)) reads them in
`/sys/class/input/event*/device`. The number of `event*` does not tell it, as Linux gives that of
a device unplugged to the next one. `UsbRadioChoice`
([usb_radio_choice.hpp](../../../cpp/lib/rc/include/rc/linux/usb_radio_choice.hpp)) says which
device is tried, and in which order:

- While a radio is held, `take()` also looks each second, whether that radio gives frames or not,
  at the devices plugged in after it. One that is a radio, and free, is held first, then the old one
  is freed.
- Else the radio held goes on, and its link is not lost. A device that is not a radio, or that
  another program holds, is not opened again as long as a radio is held, as to open one may stop
  `rc` ([risks](#risks)). One that the user may not open is tried again: Linux gives the access to a
  device a little after the device appears.
- Once the radio held is unplugged, the next look takes the last one plugged in of those that
  remain. The FS-i6S switched on is a device plugged in for Linux, so it takes over; switched off
  with its cable in, it is silent, then its device goes, and the gamepad takes over.

**A change of radio is a loss.** Each time it takes a radio, the backend tells it to `rc`,
`onSourceChanged()`, before any frame of that radio, and `rc` [loses the
link](#the-link-and-its-loss). The arm switch of the new radio may be on already: after the frames
of the old one, with its own off, that would be the gesture that arms, which the pilot did not make.
After a loss, [the arming](flight.md#the-arming) asks for a new gesture, so `rc` has nothing to know
of the flight. A radio plugged in during a flight makes the drone fall. It is a call, and not a
silence longer than `LOSS_TIMEOUT`: `rc` takes the frames before it looks at its timer, so a thread
that is late would miss the silence.

**The channels.** `channelsOf()`
([usb_radio_channels.hpp](../../../cpp/lib/rc/include/rc/linux/usb_radio_channels.hpp))
brings each input to 1000 to 2000 µs, on the channel that a map gives it. The
rest of `rc`, the [scaling](#the-scaling) first, does not know where a frame
comes from. An axis is brought from its travel, the raw values at 1000 µs and at
2000 µs that the map gives it, and held at these ends past them; with no travel
in the map, from the range that its device declares. An axis may have a dead
zone in the map: that close to the center of its travel, its channel is at 1500 µs
exactly; past it, the channel goes in a straight line from there to its end, with
no step. An input that is missing reads 1000 µs: the arm switch off, the throttle
down. A button is the exception: one that the device does not have reads as not
pressed, so 2000 µs when the map reverses it.

**The buttons that play a switch.** A gamepad has no switch: in its map, the channel of a switch is
a button and a number of positions, 2 or 3, from 1000 µs for the first to 2000 µs for the last. Each
press goes to the next position, and after the last one, back to the first. A press is the button up
at one frame and down at the next one: held, it moves once. `UsbSwitches`
([usb_switches.hpp](../../../cpp/lib/rc/include/rc/linux/usb_switches.hpp)) keeps the positions
between two frames. Each time a radio is taken, they are back to the first, disarmed and in acro,
and a button already down is not a press. As a true switch, it stays on when the arming is refused:
the button is pressed twice to try again.

Before the first report of a radio, Linux gives a button held as up: LB held as the gamepad is
plugged in would go down at that report, and arm. So the presses are told from the first state that
follows it. The port tells whether the radio has reported, `hasReported()`, and asks it before it
reads the state: what comes between the two is not a press either. The cost: LB or Y pressed before
anything else has moved does not count, and is pressed again.

The Xbox button has a report of its own in the driver `xpad`, which tells nothing of the other
buttons, and would hide one that is held. So the port has Linux keep it from the program, by
`EVIOCSMASK`: it is never the first report.

**The maps.** The map of the FS-i6S is `FS_I6S_MAP`
([usb_radio_map.hpp](../../../cpp/lib/rc/include/rc/linux/usb_radio_map.hpp)):
its inputs, their directions and their travel are measured
([hardware](../../hardware/hardware.md#rc-receiver-and-fpv-radio)). The radio
gives 211 steps from one end of a stick to the other.

That of the gamepad is `XBOX_MAP`, in the same file: the right stick for the roll and the pitch, the
left one for the yaw, the right trigger for the throttle, which is 0 released, LB for the arm switch
and Y for the mode switch, 2 positions each. LB cuts the motors with no thumb leaving a stick. The
three stick axes have a dead zone, `XBOX_DEAD_ZONE`, 10 % of their half travel: released, they stop
up to 6 % away from the center, about 6 °/s in acro. The inputs, their directions and their ranges
are measured ([hardware](../../hardware/hardware.md#gamepad)).

**The loss.** Once the radio is unplugged, a read fails and no frame is given:
`rc` is `LOST` after `LOSS_TIMEOUT`, as with the receiver, or as soon as another
radio is taken. A radio plugged in again, or freed by another program, is taken at
the next look. A program that starts with no radio, or with one that is taken, runs:
`rc` stays `STARTING`.

**The silence.** The FS-i6S switched off while its cable stays plugged in is not
gone at once: Linux keeps its device for seconds
([hardware](../../hardware/hardware.md#rc-receiver-and-fpv-radio)), and goes on
giving its last state, which would hold the link of an armed drone. Its reports
do not tell it from a radio whose sticks are still: Linux tells a report only
when it changes something. The count of its USB transfers does, which Linux keeps
in `/sys`: the radio makes some all the time, its sticks still or not. So
`UsbSilenceWatch`
([usb_silence_watch.hpp](../../../cpp/lib/rc/include/rc/linux/usb_silence_watch.hpp))
looks at that count at each beat. Unchanged for `SILENCE`, 300 ms, the radio is
silent: no frame is given, and `rc` is `LOST` after `LOSS_TIMEOUT`, half a second
in all after the last transfer. The radio stays held, and its frames start again
after three transfers in a row: a single one, which a radio makes as it is switched
off or on, would bring back the old state of its sticks. It is the same for a radio
just taken. A beat that comes late, on a laptop that hiccups, finds a count that
moved: the link is not lost for it. With no count to read, a radio held is taken as
one that sends.

A radio whose profile says that it does not send while nothing moves, as the
gamepad, is not watched.

**The first report.** Linux keeps the state of a device from its reports, and
starts with each axis at 0. Read at once, an FS-i6S plugged in with its arm
switch on would give a frame with the switch off, then one with it on: the
gesture that arms, which the pilot did not make. So what Linux kept is not
given as a frame when the profile of the radio asks for it: until the
radio held has reported something, `take()` gives nothing, and waits for nothing.
`rc` stays `STARTING` meanwhile, or `LOST`. A radio whose inputs are all where
Linux knew them reports nothing: its first frame comes once something moves, a
stick or the arm switch, and is true. The two waits add up: the FS-i6S gives its
first frame once it has reported something, and sends.

### The scripted radio

`ScriptedRcBackend`
([scripted_rc_backend.hpp](../../../cpp/lib/rc/include/rc/linux/scripted_rc_backend.hpp))
flies a simulated drone with nobody at the sticks: it gives the frames of a script to the
same `RcManager`. A script is a list of steps, `RcScriptStep`
([rc_script_step.hpp](../../../cpp/lib/rc/include/rc/linux/rc_script_step.hpp)), each with
its channels at its start and at its end. In between, each channel goes in a straight line,
to the nearest µs. After the last step, its end goes on.

The steps may be read from a YAML file, by `parseRcSequence()`
([rc_sequence_yaml.hpp](../../../cpp/lib/rc/include/rc/linux/rc_sequence_yaml.hpp)); the format
of the file is in [flight sequences](../../process/sequences.md#the-file).

**The beat.** A timer of the logical clock beats every 7 ms, as iBUS does. The place in the
script is the number of beats since the first one, times 7 ms: no time is read
([CPP-22](../../../rules/coding-rules/cpp.md#cpp-22-the-logical-time-is-never-compared-by-hand)).
So the same frames come at the same simulated times, whatever the speed of Gazebo and the
time at which the drone joined it, and none comes while it is paused. A step starts at the
first beat that is not before the end of the step before: one shorter than 7 ms may send no
frame, and does not move the steps after it. The beats count even when `rc` takes no frame,
as before the steps of the simulation are [started](sim.md#the-step).

**The threads.** In simulation, the timers of the logical clock and `rc` are called in one
thread, that of [the steps](sim.md#the-step): a beat and its frame are in the same step. The
backend does not need it: the beat only counts itself and wakes `rc`, and `take()`, in the
thread of `rc`, does the rest.

**The loss.** The timer of the loss is on the system clock, so it ends when Gazebo is paused,
or when the laptop is late. `rc` takes a frame before it looks at that timer, and there is
always one to take, the same as long as no beat came: `rc` is never `LOST`, and the script does
not move.

**Where the script is.** A listener, `AbsRcScriptListener`
([abs_rc_script_listener.hpp](../../../cpp/lib/rc/include/rc/linux/abs_rc_script_listener.hpp)),
is told of each step that starts, and of the end of the last one, in the thread of `rc`, just
before the frame.

**The end.** `stop()` ends the beat, and waits for the call in progress: after it, the manager
may be destroyed. In simulation, the program stops the steps first: the logical clock is then an
`act::timer::ManualTimerManager`, which takes a timer destroyed during its call for a fault.

### The active object

`rc` runs in the thread of an active object of `act_ao`, which the program
owns, and starts once `init()` succeeded: the manager is given it as an
`act::ao::AbsActiveObject<RcEvent>`, of which it is the handler, as
[imu](imu.md#the-active-object) is. The events, `RcEvent`
([rc_event.hpp](../../../cpp/lib/rc/include/rc/types/rc_event.hpp)), are a
`std::variant`: bytes that came, and the call of the timer of the loss,
with the number of its start. The timer is an `act::timer::Timer` of the
system clock the manager is given; the time of the data is read on its
logical clock.

The object holds `RcManager::QUEUE_CAPACITY` events: two of each kind, the
call of a timer started again since and the current one, while the handler
keeps up. A `static_assert` checks that it holds one of each kind, plus the
one handled. A call of the timer refused is an assertion. Bytes that came
are a wake-up: a flag keeps one at most waiting, which the handler clears
before it takes the frames. Bytes refused are counted by the object, and
clear the flag, so that the next ones are posted.

On the flight controller board, the object is an
`act::ao::ActiveObject<RcEvent, RcManager::QUEUE_CAPACITY>`, with a stack of
4 KB, of which `RC_STACK_BYTES` of
[rc-board-check](../../../cpp/lib/rc/tests/stm32f405/main.cpp) gives what was
used on the bench. Its priority is in
[ADR-0007](../../decisions/0007-the-control-loop-in-a-thread-of-its-own.md#decision).
`rc-board-check`, which runs without `attitude`, gives it the priority that
`baro-board-check` gives to `baro`.

### The telemetry

`RcManager` is given a node of [telemetry](telemetry.md#the-tree-and-its-paths),
under which it makes its own, `rc`. It publishes the commands of each valid
frame in its thread, just after the listeners are told, with the time of the
frame. A change of state publishes nothing.

| Group         | Channels                           | Unit | Natural rate | Scale  | Offset |
| ------------- | ---------------------------------- | ---- | ------------ | ------ | ------ |
| `rc.commands` | `roll`, `pitch`, `yaw`, `throttle` | None | 143 Hz       | 0.0001 | 0      |
| `rc.commands` | `armed`, 1 when armed, else 0      | None | 143 Hz       | 1      | 0      |
| `rc.commands` | `angle`, 1 in angle, 0 in acro     | None | 143 Hz       | 1      | 0      |

### The logs

A failure that repeats is logged at its first occurrence only, the rule of
a run of [baro](baro.md#the-logs): at the rate of the frames, a line per
failure would flood the link of the logs. As built, in
[rc_manager.cpp](../../../cpp/lib/rc/src/services/rc_manager.cpp):

| What                           | Logged                                                                                    |
| ------------------------------ | ----------------------------------------------------------------------------------------- |
| The first valid frame          | One info: `receiving`.                                                                    |
| The link is lost               | One warning, with the time since the last valid frame and the frames dropped since it.    |
| The radio changes              | One warning, when the link was up: `lost: another radio takes over`.                      |
| `RECEIVING` again after a loss | One info: `receiving again`.                                                              |
| A frame dropped                | A warning for the first one of a run, nothing for the next ones: the backend counts them. |
| `init()` fails                 | One error: no line.                                                                       |

`UsbRadioBackend` logs under the name of `rc` too, one line at each change and
none at each look for a radio:

| What                                                             | Logged                                                                                   |
| ---------------------------------------------------------------- | ---------------------------------------------------------------------------------------- |
| No radio is there, or none that the user of the program may open | One warning: `no radio: no joystick that this user may open is one`.                     |
| Another program holds the radio                                  | One warning: `taken by another program`.                                                 |
| A radio is held                                                  | One info: `radio found`, with its name, and what to do if it stays silent: move a stick. |
| The radio held sent, and sends nothing any more                  | One warning: `radio silent`.                                                             |
| It sends again                                                   | One info: `radio sends again`.                                                           |
| The radio held is unplugged                                      | One warning: `radio gone`.                                                               |
| A newer radio takes over                                         | One info: `radio found`, with its name, after the line of the link lost.                 |
| A device plugged in after the radio held is not one, or is taken | Nothing: the radio held goes on.                                                         |

A run of dropped frames starts each time `rc` enters `RECEIVING`: at its
first valid frame, and at the first one after a loss. While `LOST`, the run
that began at `RECEIVING` goes on: nothing more is logged if a frame
dropped was logged already. A frame dropped while `STARTING` is logged
once too, as a noisy line at power-up is a failure. The state is named by
`rcStateName()`.

## Debt

- The system error of a lost radio link. TBD; blocked by the system errors
  of [diag](diag.md), which has none yet.
- The channels, their ends and the arm threshold as parameters: constants
  until `params` exists, TBD; blocked by `params`.

## Rules not followed

- [CPP-18](../../../rules/coding-rules/cpp.md#cpp-18-a-failure-is-logged-where-it-is-detected):
  `IbusBackend` detects a frame dropped, but does not log it. It tells the
  manager, `onFrameDropped()`, which logs the first one of a run: only the
  manager knows the state of the link that the rule of a run needs. In the
  same way, `EvdevRadioPort` finds no radio, or one that is taken, at each
  look, and logs nothing: `UsbRadioBackend` logs what it returns when it
  changes.

## Risks

- The sum of 16 bits of iBUS misses some errors, as two that cancel out: a
  wrong frame that passes could flip the arm switch for one frame. Whether
  a component that acts on the arm switch asks for two frames in a row is
  its own design.
- iBUS comes from the decoders of Betaflight and ArduPilot, not from a
  specification: the 12 low bits of a channel, the frame every 7 ms.
- The loss of the link rests on the silence of the FS-A8S when the radio is
  off, measured on the bench
  ([tests](../../process/tests.md#manual-tests)). A failsafe set on a
  channel of the radio could make the receiver go on sending: its frames
  would never stop, and `rc` would never lose the link.
- The silence of the USB radio rests on transfers that come with its sticks still,
  seen on the FS-i6S. A radio that sends only when something moves would be lost each
  time its sticks are still: it needs a profile that says so, as that of the gamepad.
- A gamepad that stops sending with its cable in is not seen: `rc` goes on giving its
  last sticks, and LB cannot cut then. To stop the program does.
- LB pressed by mistake in flight cuts the motors, as switch A does.
- The dead zone of the gamepad comes from the sticks of one gamepad, released several times: one that
  stops farther from its center turns the drone slowly, its stick released.
- A lap of the receive ring by the DMA before the thread takes it is
  counted in `laps`, but for a lap by less than half the ring
  ([uart](uart.md#risks)), which shows only as frames dropped or missing.
- The object of `rc` adds its stack to the RAM of the board.
- The kernel sleeps for 50 ms when a USB joystick is opened, in the thread of
  `rc`, which runs the steps in simulation, so Gazebo waits meanwhile: once when the
  radio is found, and at each look, each second, for another joystick that `rc` refuses.
  While a radio is held, it is once for each joystick plugged in after it, in flight too.
  The Xbox gamepad has a driver of its own, and opens in about 1 ms the first time. To
  close it and open it again takes 33 to 42 ms. Both were measured on 2026-12-28.
