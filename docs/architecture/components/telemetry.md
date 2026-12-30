# telemetry <!-- omit from toc -->

Read by: anyone who publishes a group of signals from a component, who
changes what the drone sends to the ground or what the `backend` writes of
it, or who ports `telemetry` to a node.
Changed: when the realisation of `telemetry` changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
- [Variants](#variants)
- [Inside](#inside)
  - [The tree and its paths](#the-tree-and-its-paths)
  - [The rates and the gate](#the-rates-and-the-gate)
  - [Publishing and the blocks](#publishing-and-the-blocks)
  - [The active object](#the-active-object)
  - [The thread and its pass](#the-thread-and-its-pass)
  - [The messages and the rows](#the-messages-and-the-rows)
  - [The configuration and its numbers](#the-configuration-and-its-numbers)
  - [The counters of datalink](#the-counters-of-datalink)
  - [The memory on the board](#the-memory-on-the-board)
- [The ground](#the-ground)
  - [The store and the YAML file](#the-store-and-the-yaml-file)
  - [The receiver](#the-receiver)
  - [The order of the rows](#the-order-of-the-rows)
  - [The CSV file](#the-csv-file)
- [The test programs](#the-test-programs)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)
- [Debt](#debt)

## Code

[`cpp/lib/telemetry`](../../../cpp/lib/telemetry): what the drone
measures, estimates and decides, sent to the ground live, and written there
to one CSV file per drone and per start.

A component of the drone uses it through `TelemetryManager`
([telemetry_manager.hpp](../../../cpp/lib/telemetry/include/telemetry/services/telemetry_manager.hpp)):

- `createNode()` and `root()`, to make its nodes of the tree, as it makes its
  loggers;
- `TelemetryNode::createGroup()`
  ([telemetry_node.hpp](../../../cpp/lib/telemetry/include/telemetry/services/telemetry_node.hpp)),
  which makes a `TelemetryGroup` from its channels and its natural rate;
- `TelemetryGroup::publish()`
  ([telemetry_group.hpp](../../../cpp/lib/telemetry/include/telemetry/services/telemetry_group.hpp)),
  one call per sample: the logical time of the sample and one value per
  channel.

The groups are made at start-up, before the first configuration can come
([Publishing and the blocks](#publishing-and-the-blocks)). The `backend` uses
the targets of the ground, `quadrille-telemetry-ground`: the store of the
configuration and its YAML file, the receiver, and the CSV writer
([The ground](#the-ground)).

## Variants

`telemetry` holds no code of a node. What differs between the nodes is
given by the program, as in [baro](baro.md#variants): the thread of the
drone side, an [active object](#the-active-object), and the timer managers
of its two clocks, `time::Clocks` ([time](time.md)). Its lock is an
`act::os::Mutex`, which `act_os` makes for each node.

| Program                                               | The object of `telemetry` and its clocks                                                                                                                |
| ----------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `flight-controller-board`                             | A task of FreeRTOS at `configMAX_PRIORITIES - 5`, below the object of `datalink`, with a stack of 3 KB; the timer manager of the board for both clocks. |
| `flight-controller-sim`, `flight-controller-scripted` | A thread of the laptop; the timers of the laptop for the system clock, those of [sim](sim.md) for the logical clock.                                    |

The program also makes the [bulk lane](datalink.md#the-bulk-lane) that
carries the samples, and chooses the blocks it holds:

| Program                                               | Blocks of samples |
| ----------------------------------------------------- | ----------------- |
| `flight-controller-board`                             | 12                |
| `flight-controller-sim`, `flight-controller-scripted` | `MAX_BULK_SLOTS`  |

The board keeps them to its RAM; the simulation has no such limit.

The drone side, `quadrille-telemetry`, is the same on every node and builds
for every preset, the Wi-Fi module included, which runs no telemetry. The
ground, `quadrille-telemetry-ground`, builds for the `linux` preset only, in
`linux/` folders: it links yaml-cpp.

## Inside

### The tree and its paths

A component makes its node at start-up, `imu`, then its groups under it,
`imu.gyro`. A node has a path: `root` for the root, else names of
`[a-z0-9_-]` joined by dots, at most `PATH_SIZE` characters. A node with
channels is a **group**: it declares its **natural rate**, the rate at
which its component publishes it. A **channel** has a name, a unit, a
**scale**, the value of one count in the unit, and an **offset**, the value
of the count 0, for values far from 0; it is 0 by default. The sizes are in
[telemetry_constants.hpp](../../../cpp/lib/telemetry/include/telemetry/constants/telemetry_constants.hpp).
Those of the names, the units and the paths are choices. A group holds up to
`MAX_CHANNELS` channels, a choice; a sample is never cut between two blocks.
The description of a group does not limit it: it goes in
[parts](#the-messages-and-the-rows).

The nodes and the groups are members of their owners and linked into a list
of the tree, as the loggers are in `DiagManager`
([diag](diag.md#inside)): nothing is allocated. A node or a group that goes unlinks itself from the
list, which the programs do only after the thread has stopped.
A group is refused, and an error logged, when its name, its path, its unit,
its scale or its offset is not valid, when it has no channel or too many, or
when the tree holds `MAX_GROUPS` already; a name or a unit that holds a
comma, a quote or an end of line is among them, so that a cell of the CSV
file is always one cell. A group made after the first configuration was
applied is refused too: the columns of the file on the ground, one per
channel of every group, never change. The programs make their groups before a
configuration can come.

### The rates and the gate

Each node has a rate in Hz, 0 being off; a node with no rate of its own
follows its parent, and the root is off unless set. Every group is off before
the first configuration. A group runs at its **applied rate**: the rate of
its node, capped at its natural rate.

`SampleGate`
([sample_gate.hpp](../../../cpp/lib/telemetry/include/telemetry/services/sample_gate.hpp))
keeps or drops each sample of one group. At its natural rate, a group keeps
every sample: the clock of a sensor is not the one of the board. Below it,
the gate keeps the first sample of each period of the applied rate on the
logical clock, the periods counted from its time zero, by floor division so
that a negative time falls in its period. So two groups published with one
time at one applied rate keep the same samples, and a group at 50 Hz keeps a
subset of the times of a group at 250 Hz. A rate that does not divide the
natural rate gives uneven spacings: 300 Hz out of 1 kHz keeps one sample in 3
or 4. The gate does not depend on the time of the clock when the drone
starts, which Gazebo gives far from zero, or negative.

The samples kept with one time are a **row**.

### Publishing and the blocks

`publish()` returns at once when the group is off: the applied rate is an
atomic, read with no lock. Otherwise it takes the lock of `telemetry` once,
runs the gate, turns each value into a count on 16 bits (the value less the
offset, divided by the scale, rounded to the nearest and saturated at the
bounds of `int16_t`; `counts.hpp`) and writes the counts straight in the
block open, then releases the lock. It never takes the lock of `datalink`
nor waits for it. It returns whether the sample passed its gate, written or
counted lost, which a caller may ignore.

The block open is a place of the [bulk lane](datalink.md#the-bulk-lane): the
DMA of the UART sends it from there, so a sample is written once, and there
is no queue. A sample that does not fit seals the block, which leaves at
once, and opens the next. When no place is free, the sample is dropped and
counted lost.

The gate, the conversion and the writing are one hold of the lock, and a new
configuration seals the block and commits its rates under one hold too: so
every sample lands under the configuration whose rates kept it, and a block
never mixes two configurations.

### The active object

The drone side of `telemetry` runs in the thread of an active object of
`act_ao`, which the program owns, and starts once `init()` succeeded: the
manager is given it as an `act::ao::AbsActiveObject<TelemetryEvent>`, of
which it is the handler, as [baro](baro.md#the-active-object) and
[datalink](datalink.md#the-thread-and-the-lock) are. The events,
`TelemetryEvent`
([telemetry_event.hpp](../../../cpp/lib/telemetry/include/telemetry/types/telemetry_event.hpp)),
are a `std::variant`: the start, which `init()` posts; the pass due, which
the `act::timer::Timer` of the passes posts with the number of its start;
and the configuration whole, which `takeConfigPart()` posts. The start
starts the timer, periodic, every `TELEMETRY_PERIOD` on the system clock
the manager is given; a pass due of a timer stopped since is dropped.

The object holds `TelemetryManager::QUEUE_CAPACITY` events, twice the
kinds, as the other objects of the drone. A `static_assert` checks that it
holds one of each kind, plus the one handled. The start refused is an
assertion. The pass due and the configuration whole are wake-ups: each has
an atomic flag that keeps one at most waiting, so that a thread late by many
periods does not fill the queue, and its handling clears the flag first. A
wake-up refused is counted by the object and clears its flag again: a pass
due refused is posted at the next call of the timer, and a configuration
whole refused is applied by the next pass, which finds it whole.

The lock of `telemetry` is an `act::os::Mutex` of the manager, held where
[Publishing and the blocks](#publishing-and-the-blocks) and
[The thread and its pass](#the-thread-and-its-pass) say; on the board, a
mutex of FreeRTOS with priority inheritance. Nothing logs, posts to the
object of `telemetry` or takes the lock of `datalink` with it held:
`takeConfigPart()` posts the configuration whole once it released it. A
block of samples is opened and sealed under it, which takes no lock and never
waits, and wakes the thread of `datalink`.

The program makes the object before the manager, which posts to it until
its timer is gone, and destroys it after. It starts the object once
`init()` succeeded, then makes its groups, starts the components, which make
theirs, and makes the receiver of the configuration. An object that does not
start is the failure of the program: on the laptop, its `start()` throws
`std::system_error`, which the program catches in its own file. A component
whose `init()` fails ends the program in simulation; on the board, it stops
the start-up there: what started runs on, but the receiver is not made, so no
telemetry is sent. There, [power](power.md) is the exception: when it does not
start, the receiver is made, and the telemetry of the others is sent. At the
end, the program stops the manager, which stops the timer, then the object,
which handles the events it accepted, drops a pass due of the timer stopped,
and returns once its thread ended. Both stop before
`datalink`, which the passes send through, and before the groups are
destroyed. A configuration whole taken after the object stopped is refused,
and never applied.

With no identity, or when `datalink`, the sink of the ground or `telemetry` does
not start at power-up, the program of the flight controller board starts no
component (`startProgram()` of
[main.cpp](../../../cpp/app/flight-controller/board/main.cpp)): not `imu`,
`baro`, `rc`, `attitude`, `flight` and `power`, which take a node of the tree,
and not `esc` and `motor`, which take none. The ESC gets no frame, and the drone
does not arm: the fault shows on the ground, with nothing turning. A link lost
later changes nothing.

### The thread and its pass

The timer of the passes wakes the thread every `TELEMETRY_PERIOD`, and a
configuration whole wakes it at once
([telemetry_timings.hpp](../../../cpp/lib/telemetry/include/telemetry/constants/telemetry_timings.hpp)).
The time of a block and of a warning is read on the system clock. At each
pass, the thread:

1. takes the configuration whole, if there is one, and works out the new rates
   outside the lock;
2. under the lock, seals the block open if there is a new configuration, or if
   it was opened `FLUSH_PERIOD` ago, unless blocks wait already: a block then
   fills instead; commits the rates, and numbers the configuration;
3. on a new configuration, logs it and starts its descriptions again;
4. sends the parts of the descriptions not sent yet, group after group,
   until the sender refuses one, from which the next pass goes on; a new
   configuration starts again from the first part of the first group;
5. warns of the samples lost, once per `LOST_WARNING_PERIOD` at most.

The samples and the descriptions leave by
`AbsTelemetryUplink`, whose implementation over `datalink` is
`DatalinkTelemetryUplink`
([datalink_telemetry_uplink.hpp](../../../cpp/lib/telemetry/include/telemetry/services/datalink_telemetry_uplink.hpp)).
The uplink gives the places of the bulk lane to the samples, and holds a
`OneOfTypeSender` for the descriptions, which go to the first `backend` heard
through the [reliable delivery](datalink.md#the-reliable-delivery): a
description never waits behind samples. The next block opened after samples
are lost carries their count in `lost`, and the drone logs it.

When a configuration is applied, the thread logs one line per group on, with
its applied rate, then the seconds of a cut its blocks hold at those rates, and
the paths of the file that name no node of the tree, which it ignores.
`estimateSecondsHeld()`
([seconds_held.hpp](../../../cpp/lib/telemetry/include/telemetry/utilities/seconds_held.hpp))
computes them from the bytes each group takes a second.

### The messages and the rows

Two messages, in
[telemetry.proto](../../../cpp/lib/telemetry/proto/telemetry.proto), their ids
in [message-ids.txt](../../../cpp/config/message-ids.txt):

| Message                 | From to            | Holds                                                                                                                                        |
| ----------------------- | ------------------ | -------------------------------------------------------------------------------------------------------------------------------------------- |
| `telemetry.Config`      | `backend` to drone | Some entries of a configuration, path and rate, as a part `i` of `n` with the number the `backend` gives.                                    |
| `telemetry.Description` | drone to `backend` | A part of one group: its index, path, rates, count of channels, and some channels with name, unit, scale and offset; count of groups; start. |

A part of a description holds up to `CHANNELS_PER_PART` channels, those from
the index it gives on. It also holds the configuration and everything else of
its group, so that it is understood with no other. A channel described with no
offset has an offset of 0. A group of `MAX_CHANNELS`
takes 25 parts at each configuration. `telemetry` cuts the description itself,
as it cuts a configuration, rather than `datalink`: no other message of the
drone needs it, a cut in `datalink` changes its protocol, and the board would
hold a whole description, several KB, in RAM.

The start number of the drone is in its descriptions and its samples: a
receiver of `datalink` is given the identity of the sender, not its start, and
the file of the ground is per start.

The samples are not a message: a bulk block holds them as bytes, written by
`SamplesPacker` and read back by `SamplesReader`. The layout is in
[samples_packer.hpp](../../../cpp/lib/telemetry/include/telemetry/services/samples_packer.hpp):
a header, with the format, the start, the configuration, the samples lost just
before and the first time; then the samples, each a byte for its group, its
time only when it differs from the one before, and two bytes per channel. A
sample so costs one to three bytes more than its counts.

A row may be split between two blocks, and a block sent again comes late: the
ground merges the samples of one time and one configuration, whatever the order
they came in ([The order of the rows](#the-order-of-the-rows)).

### The configuration and its numbers

`TelemetryConfigReceiver`
([telemetry_config_receiver.hpp](../../../cpp/lib/telemetry/include/telemetry/services/telemetry_config_receiver.hpp))
receives the parts of a configuration through a `ReliableReceiver` over a
stream per node that may send one, and gives each to the manager in the thread
of `datalink`, through the `callUnlocked()` of the port of the receiver: the
lock of `datalink` is released while `takeConfigPart()` takes the lock of
`telemetry`. `ConfigAssembler` gathers them, in any order, until the
configuration is whole: it is then taken once, the parts forgotten, and a part
that comes after, of any number, starts a new assembly. A resend of a
configuration, all its parts, is so applied once; it keeps its number when no
applied rate changes. A part that is not valid, or a whole of more than
`MAX_CONFIG_ENTRIES` entries, is logged and dropped.

The drone numbers the configurations it applies from 1 at each start: the
first is number 1, whatever it turns on, and each one after that changes an
applied rate takes the next number. The number is in every block and
description made under it.

The drone sends its descriptions, every group, each time it applies a
configuration, even one equal to the one it runs: a `backend` that starts
gets them. Nothing is sent before the first configuration.

### The counters of datalink

`DatalinkTelemetry`
([datalink_telemetry.hpp](../../../cpp/lib/telemetry/include/telemetry/services/datalink_telemetry.hpp))
makes the groups of what `datalink` counts, under the node `datalink`, at `NATURAL_HZ`
natural: `datalink.link<i>.transport` and `datalink.link<i>.layer` per link,
`datalink.node` for the node layer, `datalink.reliable` for what the sender of
the logs refused, and `datalink.bulk` for the blocks of samples sent, and sent
again. A channel is what its counter
counted since the sample kept before, saturated at 32 767: the previous values
move only when the sample passes the gate of its rate, so that at a lower rate
the delta covers the whole interval. The program of the drone makes it before a
configuration can come, and publishes it every 100 ms from one thread: on the
board, the start-up task, which has nothing else to do once it started
the components but a look at the frames lost by [esc](esc.md#the-rate-of-the-frames)
each second; in simulation, the main loop of the program,
between two waits for the signal that stops it. The counters are
[datalink's own](datalink.md#the-counters).

### The share of the processor

`ProcessorTelemetry`
([processor_telemetry.hpp](../../../cpp/lib/telemetry/include/telemetry/services/processor_telemetry.hpp))
makes the group `processor`, a channel per task: the share of the processor that
the task took since the sample kept before, in percent, at `NATURAL_HZ` natural.
It is given the counters, so it knows neither the kernel nor the clock, and is
tested on the laptop. The program of the board names the tasks, the idle one
included, and publishes the group with the counters of `datalink`, from the
start-up task. In simulation, nothing makes it.

The counters are those of FreeRTOS, in cycles, read at each switch
([FreeRTOSConfig.h](../../../cpp/node/stm32f405/freertos/FreeRTOSConfig.h)). An
interrupt counts in the task that it stops. The counters are read one after the
other: a switch in between moves a few microseconds from a task to another.

### The memory on the board

`flight-controller-board` takes 113 836 bytes of the 128 KB of RAM, 15 568 of
`.data` and 98 268 of `.bss`, as `arm-none-eabi-size` prints them:

- about 54 900 without telemetry, the components that publish to it, `esc` and `motor`
  ([datalink](datalink.md#the-memory));
- about 30 000 for telemetry, beside its code;
- 21 124 for `imu`, `baro`, `rc` and `attitude`: 16 384 for their stacks, 4 KB
  each, 2 504 for their managers and 1 096 for their active objects; what is
  left holds the I2C bus, their backends, the filter of `attitude` and the
  receive ring of `rc`;
- 4 568 for `power`: 4 096 for its stack, 256 for its manager and 216 for its
  active object;
- 1 520 for `esc` and `motor`, which publish nothing: 480 for the backend of the
  ESC, its frames included, 512 for the receive ring of its telemetry line, the
  rest for that line, its port and the two managers mostly;
- 144 for `flight`, which has no thread: 136 for its manager, the rest for the
  list of the listeners of `rc`;
- 1 368 for `led` and `hmi`, which publish nothing: 1 024 for the stack of
  `led`, 232 for its active object, 88 for its manager, the rest for that of
  `hmi` and the LED.

The streams of the configuration are as many as the nodes the table of the
board holds, so that a drone still takes the configuration of a `backend`
that started again. The parts of telemetry, as measured with
`arm-none-eabi-nm --size-sort -S` on the `.elf`:

| Part                                                                           | RAM      |
| ------------------------------------------------------------------------------ | -------- |
| The 12 blocks of samples, and the bulk lane                                    | 18 688 B |
| The 4 slots of the descriptions, and their stream (`.data`)                    | 936 B    |
| `TelemetryManager`: what the thread holds                                      | 4 656 B  |
| The active object of `telemetry`, with its 3 KB stack                          | 3 308 B  |
| `DatalinkTelemetry`                                                            | 784 B    |
| `ProcessorTelemetry`, and the handles of the tasks                             | 364 B    |
| `DatalinkTelemetryUplink`, the streams of the configuration and their receiver | 1 212 B  |

In the manager, the configuration is held three times, by the assembler, by
the copy being applied and by the plan, beside the tree, the lock and the
timer of the passes. The blocks are the bulk: their number sets what a cut
holds ([Risks](#risks)), and the time the relay may take to acknowledge them
at full rate, 17 ms.

The figures of the board, measured by `telemetry-board-check`, run as
[its manual test](../../process/tests.md#manual-tests) says:

- the calls of `publish()` of a cycle take 73 us at the longest, with a sample
  of 75 channels, one of 3 and one of 2, and 302 us with 7 of 71 beside;
- the stack of the thread of `telemetry` keeps 172 words of 512 free at the
  lowest, and that of the task of the check that publishes, 2 KB too,
  266 words.

In `flight-controller-board`, with every component started, the radio off, the
ESC not answering and every group at its highest rate, 77 KB/s of counts, no
sample is lost over 26 s, the processor is used at 35 %, and the thread of
`telemetry` keeps 331 words of its 768 free, that of `datalink` 454 of its
1 024, that of `power` 677 of its 1 024, that of `led` 167 of its 256, and the
start-up task 630 of its 1 024.

## The ground

On the laptop, the `backend` makes the telemetry of the ground after its
`diag` and `datalink`, in `quadrille-telemetry-ground`
([main.cpp](../../../cpp/app/backend/main.cpp)). Its second argument is the
YAML file, `telemetry.yaml` in its working directory by default; the CSV files
go in the folder of the logs, its first argument.

### The store and the YAML file

`TelemetryConfigStore`
([telemetry_config_store.hpp](../../../cpp/lib/telemetry/include/telemetry/linux/telemetry_config_store.hpp))
holds the configuration in memory behind one entry point, `set()`: it checks
the configuration, keeps it, numbers it from 1, and sends it through a
`ReliableSender` to every flight controller that appeared and is not lost. A
drone that appears gets the current configuration, and the same one goes to
every drone. A send that finds the slots of a drone full marks it pending, and
the store retries it every `CONFIG_RETRY_PERIOD`, a second, at the next
`set()`, and at its next appearance. The `backend` gives it `CONFIG_SLOTS` slots per drone, two whole
configurations and a margin
([main.cpp](../../../cpp/app/backend/main.cpp)). A configuration refused changes nothing and
sends nothing.

The YAML file is one client of it
([telemetry_config_file.hpp](../../../cpp/lib/telemetry/include/telemetry/linux/telemetry_config_file.hpp)),
a client of an API later being another. It is read at the start of the
`backend`, then every `CONFIG_POLL_PERIOD`, and taken by its content: a save in
place truncates the file before it writes it, so a content is handled only
when two reads in a row, `CONFIG_POLL_PERIOD` apart, agree and differ from the one handled
last, which is within a second of a save. A file that does not parse, a rate
that is not a whole number of Hz from 0 to `MAX_RATE_HZ`, a path that is not
valid, or more entries than `MAX_CONFIG_ENTRIES` is refused and logged; the
configuration in memory stays. A missing file is logged once and sets an empty
configuration, every group off. yaml-cpp throws: each call is wrapped in a
`try` at the call
([telemetry_yaml.hpp](../../../cpp/lib/telemetry/include/telemetry/linux/telemetry_yaml.hpp)).
The example is [telemetry.yaml](../../../cpp/config/telemetry.yaml).

The store and the file each run in the thread of an active object that the
`backend` owns, of which it is the handler, as the manager of the drone
([The active object](#the-active-object)): the events, the start and the
call of its periodic `act::timer::Timer` on the system clock, are in
[config_store_event.hpp](../../../cpp/lib/telemetry/include/telemetry/linux/config_store_event.hpp)
and
[config_file_event.hpp](../../../cpp/lib/telemetry/include/telemetry/linux/config_file_event.hpp).
The start starts the timer, every `CONFIG_RETRY_PERIOD` for the store and
every `CONFIG_POLL_PERIOD` for the file; the call is a wake-up kept at one
by a flag, and a call of a timer stopped since is dropped. The store posts
its start when it is made; the file posts its start in `start()`, after its
first read. `pollOnce()` stays public, for the tests. The store keeps its
own mutex, a `std::mutex` of the laptop, which guards the configuration and
the drones against `set()` and the watch of `datalink`. It logs and sends
with that mutex held: the lock of `datalink` and the sink of the logs come
after it, and neither calls the store.

The `backend` stops the file, then its object, then the store, then its
object, before `datalink`: a poll or a retry posted before the stop is
dropped, its timer stopped. The file reads no more, and the store sends only
to a drone that appears, until `datalink` stops.

### The receiver

`TelemetryReceiver`
([telemetry_receiver.hpp](../../../cpp/lib/telemetry/include/telemetry/linux/telemetry_receiver.hpp))
receives the descriptions through a `ReliableReceiver`, a stream per node, and
the blocks of samples from the bulk lane, and keeps one `StartStream` per
start of each drone, which opens a writer once every group of the start is
described whole: every channel of it came, in any order and under any
configuration, a channel that came already being kept as it first came. The
writer is told a configuration once a part of every group came under it, and
the rates are those of these parts. A part that is not valid, or whose path or
count of channels is not the one held for its group, is dropped with a warning.
Blocks that come before the writer opens are held, up to a limit, then
decoded: a block is never refused for coming before its description, as after
a restart of the `backend`. A block of a start never seen closes the stream
kept, and opens another: the rows held of the old start go to its file, the new
start to a new one. The receiver remembers the last `CLOSED_STARTS_KEPT` starts
it closed for a drone, and drops a block of one of them, logged once per
start, so that a stray block never replaces the file of the current start.
When a drone is lost, the receiver writes the rows it holds and keeps the file
open: heard again with the same start, the drone goes on in the same file.

### The order of the rows

`RowReorder`
([row_reorder.hpp](../../../cpp/lib/telemetry/include/telemetry/linux/row_reorder.hpp))
holds the rows of a start and gives them back in order of time, once they are
`REORDER_WINDOW` of drone time older than the newest row. It merges the rows
of one time and one configuration into one, the samples of both and their
`lost` added, whatever the order the blocks came in. Rows of one time under
two configurations stay two rows, each with its own `config`: a row never mixes
two configurations in the file either. A row that comes later than the window is
written when it comes. Every row held is written when the `backend` stops.

### The CSV file

The writer sits behind `AbsTelemetryWriter`
([abs_telemetry_writer.hpp](../../../cpp/lib/telemetry/include/telemetry/linux/abs_telemetry_writer.hpp)):
it is given the description of the start, the rates of each configuration, then
each row; another format, MCAP for instance, would be another writer. The
first is `CsvTelemetryWriter`
([csv_telemetry_writer.hpp](../../../cpp/lib/telemetry/include/telemetry/linux/csv_telemetry_writer.hpp)):
one file per drone, per start and per run of the `backend`, its name and its
columns written once with the first description, and never changed. A value is
the offset plus the count times the scale, in the unit of the channel, with the
fewest decimals, 6 at most, that make the scale whole: one for a scale of 0.5,
none for a scale of 1. The cell of a group not in the row is empty; a time is
written with its sign. The rates of each configuration are in the log of the
ground, written by the drone when it applies it, not in the file. Each cell is
escaped as RFC 4180 asks, by
[csv_field.hpp](../../../cpp/lib/telemetry/include/telemetry/linux/csv_field.hpp),
and the file is flushed after each line.

## The test programs

Unit tests run on the laptop with doubles written in `tests/`, a recording
sink and writer, and with the manual active object and timer manager of
`act_ao` and `act_timer`, which the test runs by hand. A test plays a drone and a `backend` in one
process over the links of `datalink` in memory, a clock moved by the test, and
the scenario of the check programs with its cuts.

Four programs check planned data. Two are the drone: `telemetry-board-check`
on the flight controller board, `telemetry-sim-check` on the laptop. Two are the
ground of either: `telemetry-ground-check`, which checks every sample through
configurations and cuts, and `telemetry-load-check`, which measures the
throughput. For the first, the drone publishes the groups of
`CheckGroups`
([check_groups.hpp](../../../cpp/lib/telemetry/tests/check/check_groups.hpp)),
each channel a known function of the time of its sample. `check.wide` has
`MAX_CHANNELS` channels, and a natural rate of 50 Hz, so that it alone stays
within the [throughput](#risks). The task of the board
computes the values of a cycle first, then times only the calls of
`TelemetryGroup::publish()`, and logs the longest of a cycle. The ground
([telemetry_ground_check.hpp](../../../cpp/lib/telemetry/tests/linux/telemetry_ground_check.hpp))
plays the phases of
[check_phases.hpp](../../../cpp/lib/telemetry/tests/linux/check_phases.hpp):
it sets a configuration, cuts its own link, and `CheckVerdict` checks every row
written against what the rates should give. They need one `flight-controller`
on the network, started fresh: the verdict checks one start of one drone.

For the second, it publishes the groups of `LoadGroups`
([load_groups.hpp](../../../cpp/lib/telemetry/tests/check/load_groups.hpp)),
under `load`, off until `telemetry-load-check` turns on as many as it is asked:
each adds 142 KB/s of counts. It logs the rate and the samples lost each
second, checks every value, and passes when none is lost nor wrong.
[tests](../../process/tests.md#manual-tests) says how they run.

## Rules not followed

- [CPP-22](../../../rules/coding-rules/cpp.md#cpp-22-the-logical-time-is-never-compared-by-hand):
  `SampleGate` computes the period of a sample from its time on the logical
  clock, and waits for no timer on `clocks.logical`. The times are those of
  the samples, which the periods must follow so that groups at one rate keep
  the same times: a timer waits for a duration, and gives no period to a
  time it is given.
- [CPP-22](../../../rules/coding-rules/cpp.md#cpp-22-the-logical-time-is-never-compared-by-hand):
  `RowReorder` holds a row for `REORDER_WINDOW` by comparing its time with
  the newest of its start. The times are those of the drone, read on the
  ground from its rows, where no timer of `act_timer` runs on its logical
  clock.
- [CPP-22](../../../rules/coding-rules/cpp.md#cpp-22-the-logical-time-is-never-compared-by-hand):
  `CheckVerdict`, of the check programs, computes from the times of the rows
  the times each rate keeps, to find a sample that is missing or at the wrong
  time: that is what it checks, and a timer cannot give it.

## Risks

- The throughput. From the board to the ground, about a megabyte of samples a
  second at the most, with losses when the laptop is busy
  ([datalink](datalink.md#limitations)). The whole loop at 250 Hz, 27 channels,
  the setpoint and the thrusts among them, takes under 2 % of it, and at
  1000 Hz under 7 %.
- The processor of the board pays for the throughput: `telemetry-board-check`
  uses 18 % of it for 143 KB/s of counts and 58 % for 994 KB/s, the making of
  the values included. Beside the flight loop at 1000 Hz, a temporary build of
  `flight-controller-board` with the load of `telemetry-load-check`, the
  motors disarmed and the radio off, leaves 23 % of it at 994 KB/s, and 22 %
  with every group of the drone at its highest rate and 6 groups of the load,
  891 KB/s; 69 % are left with the groups of the drone alone, 39 KB/s. The
  loop does not feel it: from a sample of the IMU to the end of its turn,
  0.59 ms on average and 0.97 ms at the longest at 891 KB/s, against 0.55 and
  0.96 ms with no telemetry, over 21 s each, and no sample is missed. What
  publishes at the priority of `datalink` does: about 1 % of the cycles of the
  load start late. The control is not in these figures, as the loop holds it at
  its start while the motors are cut: one fed with the same samples and tied to
  no motor takes 24 us a turn, 2.4 % of the processor, in angle.
- A large group waits longer for its file: at most about 80 parts of
  descriptions a second go through their 4 slots, which are acknowledged once
  per `RELIABLE_ACK_PERIOD`, 50 ms
  ([datalink](datalink.md#the-reliable-delivery)): one to two seconds for 500
  channels. The samples that come
  meanwhile are held by the ground, up to a limit.
- A recording may begin with samples of before the `backend`: the board and the
  `gateway` keep the first blocks that no `backend` took, however old, and give
  them to the next one. The time of the rows then jumps. And a `backend`
  started less than `LOST_AFTER`, 1 s, after the end of another one may have a
  gap in its first second, which ends when the board tells the first one lost:
  0.03 s at 77 KB/s, 0.6 to 0.9 s at 665 KB/s or more.
- A cut holds what the blocks hold: on the board, 12 blocks, 17 KB, about 2 s
  of the IMU (9 channels at 250 Hz), about 1 s of the whole loop at 250 Hz, and
  17 ms at full rate; `estimateSecondsHeld()` computes it for each
  configuration. In a cut of the Wi-Fi, the 40 blocks of the `gateway` come on
  top: about 4 s more of either, one block leaving the board per `FLUSH_PERIOD`
  at least, and 57 ms more at full rate. So above a few tens of KB/s, a cut of a
  few seconds leaves a gap in the recording, against
  [QG-3](../../specs/context.md#quality-goals). The samples lost are counted in
  `lost`. The blocks are RAM the flight software will want.
- What the `gateway` holds is lost when it restarts: the board let go of it
  once the `gateway` acknowledged it.
- A block lost takes with it the part of a row it held: the other part is
  written as a row of its own.
- A publication takes the lock of `telemetry`, which the thread holds to seal
  the block and to commit the rates (a call into the tree), and which
  `takeConfigPart`, in the thread of `datalink`, and `takeWholeConfig` hold to
  take a part and to copy the entries. The loop may wait for the longest of
  those holds, which the priority inheritance of the mutex bounds. A
  `publish()` of 75 channels holds it for 75 conversions
  ([the figures of the board](#the-memory-on-the-board)).
- The blocks leave in the thread of `datalink`: when the loop leaves it little
  time, they fill, and samples are lost, counted. In
  simulation, a Gazebo that goes much faster than real time does the same, as the
  passes are on the system clock. With the example YAML file, on 2026-12-24, no
  sample was lost at real time nor at 5 times it; some were with Gazebo as fast as
  it goes.
- A `backend` that restarts while a drone runs opens a new file: the rows of
  one start of the drone may be in two files, and the descriptions are sent
  again at its next configuration.
- The CSV is flushed after each line, in the thread of `datalink`.
- A drone and a `backend` of two builds may not understand each other, and are
  updated together. A `backend` that reads descriptions in parts drops those of
  a drone that sends a group whole: with a warning for a group of 1 to 3
  channels, while one of 4 or 5 does not decode, and `datalink` counts it as
  malformed, with no log. A `backend` that reads a group whole may take the
  first part of a wide group for the group, and write wrong values. A
  `backend` that does not know the offset of a channel ignores it, with no
  log: the pressure reads 101 325 Pa too low, the heading 180° too low.

## Debt

- The reliable senders of the other components are not in `datalink.reliable`
  yet: only the logs are.
- The telemetry of the Wi-Fi module is not made.
- The check programs send no logs to the ground.
- Measured before the bulk lane, the check with the board passed on the first
  run after a reset of the Wi-Fi module, 7 runs of 7, and lost samples in the
  later ones, 6 runs of 6, with or without a wide group. With the bulk lane,
  on 2026-12-29, runs one after the other with a reset of the module only, not
  of the board, lost no block on a quiet laptop. TBD: whether later runs with
  no reset still lose samples; blocked by such runs on the bench.
