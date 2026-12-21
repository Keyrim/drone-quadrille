# wifi <!-- omit from toc -->

Read by: anyone who needs the Wi-Fi connection of a node, or who ports
`wifi` to a node.
Changed: when the realisation of `wifi` changes, after the owner's
approval.

## Table of contents <!-- omit from toc -->

- [Code](#code)
- [Variants](#variants)
- [Inside](#inside)
- [Rules not followed](#rules-not-followed)
- [Risks](#risks)

## Code

[`cpp/lib/wifi`](../../../cpp/lib/wifi): the connection of a node to the
Wi-Fi network: joined, kept, and its state told. The network (SSID and
password) is given to `WifiManager` by its program, which knows where the
values come from.

## Variants

One driver per node, behind `AbsWifiDriver`, each in its own target, which
the program links. Only the Wi-Fi module has one. The laptop has none, as
it is on the network of its host, and the flight controller board has no
Wi-Fi.

| Driver          | Target                   | Wi-Fi of         |
| --------------- | ------------------------ | ---------------- |
| `EspWifiDriver` | `quadrille-wifi-esp32c3` | The Wi-Fi module |

`EspWifiDriver` makes a station with DHCP over ESP-IDF, at start-up, where
ESP-IDF allocates its buffers, its power save off
([hardware](../../hardware/hardware.md#wi-fi-module) says why). It calls
its listener from the task of the default event loop of ESP-IDF only, the
one writer the latch of the status needs: a join that ESP-IDF refuses at
once is posted to that loop too, and told as a disconnection, so that the
manager joins again. The NVS of ESP-IDF is not used, by the Wi-Fi nor by
the radio ([sdkconfig.defaults](../../../cpp/node/esp32c3/sdkconfig.defaults)):
nothing of a join is written to the flash and nothing initialises the NVS,
at the cost of a full calibration of the radio at each start. The module
gives DHCP the name that ESP-IDF gives it by default.

## Inside

`WifiManager` is given the clocks, the diag, its driver and a `WifiConfig`.
It is the listener of its driver (`AbsWifiDriverListener`): the driver
tells it when the node got an address, lost it, or was disconnected, with
the reason of the chip, or of the driver for a join refused at once, from
its own task.

- **The states**: `OFF`, `JOINING`, `CONNECTED`. An empty SSID logs an
  error and leaves the manager `OFF`, `init()` succeeding. Else `init()`
  goes `JOINING`, starts the driver and asks it to join; a driver that
  does not start fails `init()`, back to `OFF`. An address makes it
  `CONNECTED`, with the address in host order, the signal and the channel
  of that moment. A disconnection from `CONNECTED` goes back to `JOINING`.
  So does the loss of the address, with no new join: the station is still
  associated, and the driver gets an address again or disconnects.
- **The loop**: each disconnection starts a timer of the system clock
  (`act_timer`), `RECONNECT_DELAY`, which asks the driver to join again;
  for ever, with no limit. The timer is started from the task of the
  driver, and stopped there when an address comes; its call runs in the
  thread of the timer manager, and joins only if the timer was not
  stopped or started again since (`isCurrent()`). The driver never waits:
  its join returns, and tells its outcome later.
- **The status**: `status()` is read from any task, of any priority. The
  four values are kept as a latch of two copies of atomic words, with one
  writer at a time: `init()`, which writes `JOINING` before it starts the
  driver, and `OFF` again if the driver does not start; then the callbacks
  of the driver, all from one task. A reader
  uses the copy the writer is not changing, so it sees one moment, never
  the new state with the old address, and never waits for the writer;
  nothing is allocated nor locked.
- **The listeners**: a component adds an `AbsWifiListener` before `init()`,
  up to `MAX_LISTENERS`, kept in a fixed array. Each is called on each
  change of the status, in the context that learned it, so it must be
  short. The first `JOINING` is told from `init()`, before the driver
  starts, and so is the `OFF` of a driver that does not start; the others
  from the task of the driver.
- **The logs**, as `wifi`: joining the SSID; connected, with the address,
  the channel and the signal; the network lost, or the join failed, and
  the reason, as a number: the driver of a node may log its name. The same
  reason failing again is logged once per run of failures; a new reason,
  or a join that succeeded in between, logs again. A join that keeps
  failing so fills no log, but for the line in debug that `EspWifiDriver`
  logs at a join that leaves less stack than every join before
  ([risks](#risks)). The password is never logged. A
  failed start of the driver is logged by the driver, with the step that
  failed, and not again by the manager.
- **The reason**: one number, of two origins. Below 256, it is a reason of
  the 802.11 disconnection, given by the chip. From 0x101 up, it is an
  error of ESP-IDF on 16 bits (0x3000 and up for the errors of the Wi-Fi),
  of a join refused at once, or 0xFFFF for `ESP_FAIL`.

## Rules not followed

- [CPP-7](../../../rules/coding-rules/cpp.md#cpp-7-no-dynamic-allocation-on-a-board-once-started):
  the Wi-Fi of ESP-IDF allocates per packet, inside its own code. The
  manager, its listeners and `EspWifiDriver` once started allocate
  nothing.

## Risks

- The status has one writer: a second task that called the callbacks of
  the driver, from the moment `init()` starts it, would break the latch.
  Each driver calls them from one task only, and never after a start that
  failed (`AbsWifiDriver`); on the Wi-Fi module, the event loop of
  ESP-IDF.
- A listener that blocks holds the task of the driver.
- On the Wi-Fi module, the listeners run on the stack of the task of the
  default event loop of ESP-IDF, 2304 bytes by default
  (`CONFIG_ESP_SYSTEM_EVENT_TASK_STACK_SIZE`). The check of the module
  prints what is left: 1892 bytes after a join, the logs of the manager
  included. A listener that needs more raises it.
- The rejoin runs the join of the driver in the thread of the timers, on
  its stack. On the Wi-Fi module, `EspWifiDriver` logs in debug the stack
  its calling task has left, at its first join and then only when that is
  less than after every join before: the rejoin comes about once a second
  while the network is away, and a line each time would fill the lines kept
  for the ground. `esp32c3-board-check` prints what the thread of the timers
  has left. On the bench of commit `9c87894`, the first join, from the task
  `main` of 3584 bytes, left 2204 bytes. The stack of the thread of the
  timers, after the checks, is in
  [datalink](datalink.md#variants).
- A call of the rejoin timer may pass the check of `isCurrent()` just
  before the task of the driver stops the timer on an address: the join
  then comes once, after the address, on a station that is connected. What
  ESP-IDF does with it is not checked: if it drops the connection, the
  driver tells a disconnection and the manager joins again after the
  delay.
- A disconnection that arrives while the timer runs restarts it: a
  driver that disconnects more often than `RECONNECT_DELAY` is never
  asked to join again.
