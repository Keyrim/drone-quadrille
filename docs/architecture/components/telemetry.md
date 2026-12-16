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
  - [Publishing and the queues](#publishing-and-the-queues)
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
to one CSV file per drone and per start. The design this realises, with the
choices weighed, is
[the spec](../../superpowers/specs/2026-12-15-telemetry-design.md).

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
([Publishing and the queues](#publishing-and-the-queues)). The `backend` uses
the targets of the ground, `quadrille-telemetry-ground`: the store of the
configuration and its YAML file, the receiver, and the CSV writer
([The ground](#the-ground)).

## Variants

The thread and its lock are written for each node, behind
`AbsTelemetryDriver`
([abs_telemetry_driver.hpp](../../../cpp/lib/telemetry/include/telemetry/services/abs_telemetry_driver.hpp)),
each in its own target, which the program links, as in
[datalink](datalink.md#variants):

| Driver                    | Target                          | Runs                                                                                                                                                           |
| ------------------------- | ------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `ThreadTelemetryDriver`   | `quadrille-telemetry-linux`     | A thread of the OS and a mutex, on the laptop.                                                                                                                 |
| `FreeRtosTelemetryDriver` | `quadrille-telemetry-stm32f405` | A task of FreeRTOS at `configMAX_PRIORITIES - 4`, below the tasks of the sensors and of `datalink`, a stack of its own, and a mutex with priority inheritance. |

The rest of the drone side, `quadrille-telemetry`, is the same on every
node and builds for every preset, the Wi-Fi module included, which runs no
telemetry. The ground, `quadrille-telemetry-ground`, builds for the `linux`
preset only, in `linux/` folders: it links yaml-cpp and `act_text`.

## Inside

### The tree and its paths

A component makes its node at start-up, `imu`, then its groups under it,
`imu.gyro`. A node has a path: `root` for the root, else names of
`[a-z0-9_-]` joined by dots, at most `PATH_SIZE` characters. A node with
channels is a **group**: it declares its **natural rate**, the rate at
which its component publishes it. A **channel** has a name, a unit and a
**scale**, the value of one count in the unit. The sizes are in
[telemetry_constants.hpp](../../../cpp/lib/telemetry/include/telemetry/constants/telemetry_constants.hpp),
sized so that the description of a group fits one record.

The nodes and the groups are members of their owners and linked into a list
of the tree, as the loggers are in `DiagManager`
([diag](diag.md#inside)): nothing is allocated. A node or a group that goes unlinks itself from the
list, which the programs do only after the thread has stopped.
A group is refused, and an error logged, when its name, its path, its unit
or its scale is not valid, when it has no channel or too many, or when the
tree holds `MAX_GROUPS` already; a name or a unit that holds a comma, a quote
or an end of line is among them, so that a cell of the CSV file is always one
cell. A group made after the first configuration was applied is refused too:
the columns of the file on the ground, one per channel of every group, never
change. The programs make their groups before a configuration can come.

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

### Publishing and the queues

`publish()` returns at once when the group is off: the applied rate is an
atomic, read with no lock. Otherwise it takes the lock of `telemetry` once,
runs the gate, turns each value into a count on 16 bits (the value divided by
the scale, rounded to the nearest and saturated at the bounds of
`int16_t`; `counts.hpp`) and queues the sample, then releases the lock. It
never takes the lock of `datalink` nor waits for it. It returns whether the
sample passed its gate, queued or counted lost, which a caller may ignore.

There are two queues of `SAMPLE_QUEUE` samples, one that the groups fill and
one that the thread packs; the thread swaps them under the lock, which takes
no time proportional to the samples. A sample that finds its queue full is
dropped and counted lost. The gate, the conversion and the queuing are one
hold of the lock, and a new configuration is committed under the same lock as
the swap: so every sample lands under the configuration whose rates kept it,
and a row never mixes two configurations.

### The thread and its pass

A timer of the system clock wakes the thread every `TELEMETRY_PERIOD`, and a
configuration whole wakes it at once
([telemetry_timings.hpp](../../../cpp/lib/telemetry/include/telemetry/constants/telemetry_timings.hpp)).
At each pass, the thread:

1. takes the configuration whole, if there is one, and works out the new rates
   outside the lock;
2. swaps the queues, committing the rates under the same lock;
3. packs the samples of the queue swapped and sends each record full; on a
   new configuration it first sends the record in progress, so that a record
   holds one configuration, then numbers the configuration, logs it and
   starts its descriptions again;
4. sends the record whose first sample is `FLUSH_PERIOD` old;
5. sends the descriptions not sent yet, until the sender refuses one;
6. warns of the samples lost, once per `LOST_WARNING_PERIOD` at most.

The thread alone calls the uplink, and holds no lock around the call:
`AbsTelemetryUplink`, whose implementation over `datalink` is
`DatalinkTelemetryUplink`
([datalink_telemetry_uplink.hpp](../../../cpp/lib/telemetry/include/telemetry/services/datalink_telemetry_uplink.hpp)).
The uplink holds two `OneOfTypeSender`, one for the samples over
`TELEMETRY_SLOTS` slots and one for the descriptions over a few of their
own, so that a description never waits behind samples; both go to the first
`backend` heard, through the [reliable delivery](datalink.md#the-reliable-delivery),
which keeps each record until the `backend` acknowledges it. A record that
finds the slots full is dropped, its samples counted lost; the next record
kept carries the count in `lost`, and the drone logs it.

When a configuration is applied, the thread logs one line per group on, with
its applied rate, then the seconds of a cut its slots hold at those rates, and
the paths of the file that name no node of the tree, which it ignores.
`estimateSecondsHeld()`
([seconds_held.hpp](../../../cpp/lib/telemetry/include/telemetry/utilities/seconds_held.hpp))
computes the seconds from the fastest group on and the bytes of a row. The
flush period bounds the figure: a record leaves once its first sample is
`FLUSH_PERIOD` old, so at a light load it holds the rows of that period, not
`ROWS_SIZE` bytes of them.

### The messages and the rows

Three messages, in
[telemetry.proto](../../../cpp/lib/telemetry/proto/telemetry.proto), their ids
in [message-ids.txt](../../../cpp/config/message-ids.txt):

| Message                 | From to            | Holds                                                                                                                                  |
| ----------------------- | ------------------ | -------------------------------------------------------------------------------------------------------------------------------------- |
| `telemetry.Config`      | `backend` to drone | Some entries of a configuration, path and rate, as a part `i` of `n` with the number the `backend` gives.                              |
| `telemetry.Description` | drone to `backend` | One group: its index, path, rates, channels with name, unit and scale; the count of groups; the configuration; the start of the drone. |
| `telemetry.Samples`     | drone to `backend` | Rows, the configuration, the samples lost just before, and the start of the drone.                                                     |

The start number of the drone is in its descriptions and its samples: a
receiver of `datalink` is given the identity of the sender, not its start, and
the file of the ground is per start.

A row is packed by `SamplesPacker`
([samples_packer.hpp](../../../cpp/lib/telemetry/include/telemetry/services/samples_packer.hpp)),
and read back by `SamplesReader`: the time since the row before as a varint,
the mask of the groups in the row, then the counts of each group of the mask.
The packing spends a few bytes per row, not per group. A record holds
`ROWS_SIZE` bytes of rows.

A row may be split between two records: the packer adds sample by sample, and
when a sample does not fit it answers that the record is full, the row being
made is closed in it, and the sample goes first into the next record, which
opens a row of the same time. The ground merges the rows of one time and one
configuration ([The order of the rows](#the-order-of-the-rows)); so do the samples of one
time that reach two passes of the thread, the gyro before it runs and the PID
after.

### The configuration and its numbers

`TelemetryConfigReceiver`
([telemetry_config_receiver.hpp](../../../cpp/lib/telemetry/include/telemetry/services/telemetry_config_receiver.hpp))
receives the parts of a configuration through a `ReliableReceiver` over a
stream per node that may send one, and gives each to the manager in the thread
of `datalink`. `ConfigAssembler` gathers them, in any order, until the
configuration is whole: it is then taken once, the parts forgotten, and a part
that comes after, of any number, starts a new assembly. A resend of a
configuration, all its parts, is so applied once; it keeps its number when no
applied rate changes. A part that is not valid, or a whole of more than
`MAX_CONFIG_ENTRIES` entries, is logged and dropped.

The drone numbers the configurations it applies from 1 at each start: the
first is number 1, whatever it turns on, and each one after that changes an
applied rate takes the next number. The number is in every record and
description made under it.

The drone sends its descriptions, every group, each time it applies a
configuration, even one equal to the one it runs: a `backend` that starts
gets them. Nothing is sent before the first configuration.

### The counters of datalink

`DatalinkTelemetry`
([datalink_telemetry.hpp](../../../cpp/lib/telemetry/include/telemetry/services/datalink_telemetry.hpp))
makes the groups of what `datalink` counts, under the node `datalink`, at `NATURAL_HZ`
natural: `datalink.link<i>.transport` and `datalink.link<i>.layer` per link,
`datalink.node` for the node layer, and `datalink.reliable` for what the
senders of the logs and of the samples refused. A channel is what its counter
counted since the sample kept before, saturated at 32 767: the previous values
move only when the sample passes the gate of its rate, so that at a lower rate
the delta covers the whole interval. The program of the drone makes it before a
configuration can come, and publishes it from one task. The counters are
[datalink's own](datalink.md#the-counters).

### The memory on the board

`flight-controller-board` takes 82 416 bytes of RAM, 28 756 of `.data` and
53 660 of `.bss`, against 56 520 before telemetry: 25 896 bytes more.
`.data` grows by 14 832 bytes, which are in flash too, and the code by 20 464
bytes. Its streams of the configuration are as many as the nodes its table
holds, so that a drone still takes the configuration of a `backend` that
started again. As measured with `arm-none-eabi-nm --size-sort -S` on the `.elf`:

| Part                                                                                                             | RAM      |
| ---------------------------------------------------------------------------------------------------------------- | -------- |
| The 64 slots of the samples, and their stream (`.data`: a stream starts its counters at 1)                       | 13 896 B |
| The 4 slots of the descriptions, and their stream (`.data`)                                                      | 936 B    |
| `TelemetryManager`: its two queues of `SAMPLE_QUEUE` samples, 2 304 B, and about 4.5 KB of what the thread holds | 6 776 B  |
| `FreeRtosTelemetryDriver`: its stack, 2 048 B, and its task and mutex                                            | 2 296 B  |
| `DatalinkTelemetry`                                                                                              | 712 B    |
| `DatalinkTelemetryUplink`, the streams of the configuration and their receiver                                   | 1 280 B  |

The 4.5 KB is the difference: the configuration is held three times, by the
assembler, by the copy being applied and by the plan, beside the record being
packed and the tree. The slots are the bulk, and the owner's choice of 64 sets
what a cut holds ([Risks](#risks)). The stack of the start-up task of the
program, 1 024 words, is not measured with telemetry started, nor is the
stack left free in the task of `telemetry`; the longest `publish()` and the
longest wait of the thread in a send are not measured either: TBD, blocked by
the run of `telemetry-board-check` on the board.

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
a thread of the store retries it every second, at the next `set()`, and at its
next appearance. The `backend` gives it `CONFIG_SLOTS` slots per drone, two whole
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

### The receiver

`TelemetryReceiver`
([telemetry_receiver.hpp](../../../cpp/lib/telemetry/include/telemetry/linux/telemetry_receiver.hpp))
receives the descriptions and the records of samples through two
`ReliableReceiver`, a stream per node each, and keeps one `StartStream` per
start of each drone, which opens a writer once every group of the start is
described. Records that come before are held, up to a limit, then decoded: a
record is never refused for coming before its description, as after a restart
of the `backend`. A record of a start never seen closes the stream kept, and
opens another: the rows held of the old start go to its file, the new start
to a new one. The receiver remembers the last `CLOSED_STARTS_KEPT` starts it closed for a
drone,
and drops a record of one of them, logged once per start, so that a stray
record never replaces the file of the current start. When a drone is lost, the
receiver writes the rows it holds and keeps the file open: heard again with
the same start, the drone goes on in the same file.

### The order of the rows

`RowReorder`
([row_reorder.hpp](../../../cpp/lib/telemetry/include/telemetry/linux/row_reorder.hpp))
holds the rows of a start and gives them back in order of time, once they are
`REORDER_WINDOW` of drone time older than the newest row. It merges the rows
of one time and one configuration into one, the samples of both and their
`lost` added, whatever the order the records came in. Rows of one time under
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
the count times the scale, in the unit of the channel, the cell of a group not
in the row empty; a time is written with its sign. The rates of each
configuration are in the log of the ground, written by the drone when it
applies it, not in the file. Each line is made with `act_text`, which escapes
it as RFC 4180 asks, and the file is flushed after each line.

## The test programs

Unit tests run on the laptop with doubles written in `tests/`: a manual driver
and a recording sink and writer. A test plays a drone and a `backend` in one
process over the links of `datalink` in memory, a clock moved by the test, and
the scenario of the check programs with its cuts.

Three programs send planned data, which the ground checks: `telemetry-board-check`
on the flight controller board, `telemetry-sim-check` on the laptop, and the
ground of either, `telemetry-ground-check`. The drone publishes the groups of
`CheckGroups`
([check_groups.hpp](../../../cpp/lib/telemetry/tests/check/check_groups.hpp)),
each channel a known function of the time of its sample. The task of the board
computes the values of a cycle first, then times only the calls of
`TelemetryGroup::publish()`, and logs the longest of a cycle. The ground
([telemetry_ground_check.hpp](../../../cpp/lib/telemetry/tests/linux/telemetry_ground_check.hpp))
plays the phases of
[check_phases.hpp](../../../cpp/lib/telemetry/tests/linux/check_phases.hpp):
it sets a configuration, cuts its own link, and `CheckVerdict` checks every row
written against what the rates should give. They need one `flight-controller`
on the network, started fresh: the verdict checks one start of one drone.
[tests](../../process/tests.md#manual-tests) says how they run.

## Rules not followed

- [CPP-22](../../../rules/coding-rules/cpp.md#cpp-22-the-logical-time-is-never-compared-by-hand):
  `SampleGate` computes the period of a sample from its time on the logical
  clock. The times are those of the samples, which the periods must follow so
  that groups at one rate keep the same times, not a wait made with `time`.
- [CPP-22](../../../rules/coding-rules/cpp.md#cpp-22-the-logical-time-is-never-compared-by-hand):
  `RowReorder` compares the time of a row with the newest of its start to hold
  it for `REORDER_WINDOW`. The times are those of the drone, which orders
  its rows, and no timer of `time` knows them.
- [CPP-22](../../../rules/coding-rules/cpp.md#cpp-22-the-logical-time-is-never-compared-by-hand):
  `CheckVerdict`, of the check programs, computes from the times of the rows
  the times each rate keeps, to find a sample that is missing or at the wrong
  time: that is what it checks, and a countdown cannot give it.

## Risks

- The throughput. The whole loop at 250 Hz, 27 channels, takes about 90 records
  a second, about 19 KB/s, of the 26 to 31 KB/s measured through the `gateway`,
  which the logs share
  ([datalink](datalink.md#variants)). The rates that hold are known with the
  loop.
- A cut holds what its slots hold: 64 slots of `ROWS_SIZE` bytes of rows,
  about 1.9 s of the IMU (9 channels at 250 Hz), about 0.7 s of the whole loop
  at 250 Hz, about 1.8 s at 100 Hz, as `estimateSecondsHeld()` computes
  them. A cut longer loses samples, counted in `lost`. The slots are RAM the
  flight software will want.
- A row may be split between two records, which the ground merges. A record
  lost takes with it the half of a row it held: the other half is written as a
  row of its own.
- A publication takes the lock of `telemetry`, which the thread holds to swap
  the queues and to commit the rates (a call into the tree), and which
  `takeConfigPart`, in the thread of `datalink`, and `takeWholeConfig` hold to
  take a part and to copy the entries. The loop may wait for the longest of
  those holds, which the priority inheritance of the mutex bounds, and which
  the board check is to measure.
- The thread falls behind when `datalink` holds its lock long or the loop
  leaves it little time: the queue fills, and samples are lost, counted.
- A `backend` that restarts while a drone runs opens a new file: the rows of
  one start of the drone may be in two files, and the descriptions are sent
  again at its next configuration.
- The CSV is flushed after each line, in the thread of `datalink`.

## Debt

- `act_text` and `act_files`, of ACT-Cpp-Packages, write the CSV. Their CMake
  links `act_logger`, which their code never includes. Until
  ACT-Cpp-Packages drops it, an empty `act_logger` INTERFACE target stands for
  it in [CMakeLists.txt](../../../cpp/CMakeLists.txt), and `act_logger` is never
  built. It is removed when the submodule moves to the version that drops the
  link.
- The example YAML sets every rate to 0: `imu` and `baro` are in it, but name
  no node, as they are not in the `flight-controller` yet, and the drone logs
  them as ignored. They get their natural rates when `imu` and `baro` enter the
  program.
- The reliable senders of the other components are not in `datalink.reliable`
  yet: only the logs and the samples are.
- The telemetry of the Wi-Fi module is not made.
- The check programs send no logs to the ground, and the bench of
  `telemetry-board-check` with the board is TBD, blocked by the bench run.
