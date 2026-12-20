# The threads, active objects and timers of ACT-Cpp-Packages: implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use
> superpowers:subagent-driven-development or superpowers:executing-plans to
> implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for
> tracking.

**Goal:** Replace the threads, countdowns, periodic calls and locks of our
own in `cpp/` with `act_os`, `act_ao` and `act_timer` of ACT-Cpp-Packages,
keeping only the time of the board on TIM5.

**Architecture:** Each node builds one port of `act_os`. Each component is
given `time::Clocks` (two `act::timer::AbsTimerManager &`, `system` and
`logical`) and, when it has a thread, an `act::ao::AbsActiveObject<TMsg> &`
it handles; the program owns, starts and stops the objects and the
managers. The board has its own `AbsTimerManager` on TIM5; the simulation
drives the logical clock with a `ManualTimerManager` fed by Gazebo. The old
`time` (drivers, `Timeout`, `Timer`) stays beside the new one until the
last code task removes it.

**Tech Stack:** C++20, CMake presets `linux`, `stm32f405`, `esp32c3`;
FreeRTOS on the STM32F405, ESP-IDF on the ESP32-C3, Linux; GoogleTest;
ACT-Cpp-Packages at `4b5e285` (`act_foundation`, `act_os`, `act_ao`,
`act_timer`).

**Spec:** [the design](../specs/2026-12-20-act-bricks-design.md),
approved by the owner. Read it with this plan: the plan argues from it.

## Global Constraints

- Every task loads, per [AGENTS.md](../../../AGENTS.md): `rules/global.md`,
  `rules/contributing.md`, `rules/coding-rules/cpp.md`, the doc of each
  component it touches and its ADRs, and `docs/process/setup.md`.
- Library: `libs/ACT-Cpp-Packages` at `4b5e285` of `integration/all-bricks`.
  If that commit is gone after its merge, take `master` of the library.
- `ACT_OS_PORT`: `act_os_std` on `linux`, `act_os_freertos` on `stm32f405`,
  `act_os_espidf` on `esp32c3`, set in the node's own `node.cmake`.
- FreeRTOS of the board: `configUSE_RECURSIVE_MUTEXES` 1,
  `configTASK_NOTIFICATION_ARRAY_ENTRIES` 2, `INCLUDE_xSemaphoreGetMutexHolder`
  1, `INCLUDE_vTaskDelete` 1. The last notification of each task is the
  library's: no code of `cpp/` uses it. The tick stays at 1000 Hz.
- ESP-IDF of the module: `CONFIG_FREERTOS_TASK_NOTIFICATION_ARRAY_ENTRIES=2`,
  `CONFIG_FREERTOS_HZ=1000`.
- A component reads the time from its manager (`clocks.system.now()`,
  `clocks.logical.now()`), never from `act::os::Clock::now()`.
- A delay of `act_timer` is 1 ms at least.
- No post, no notification, no start nor stop of a timer while an
  `act::os::CriticalSection` is held; no start nor stop of a timer in an
  interrupt.
- No allocation on a board once started (CPP-7). No exception thrown
  (CPP-5): on Linux, `start()` of an active object and of `TimerManager`
  throw `std::system_error`, and the program wraps each in a `try` in its
  own file and turns it into a failed start.
- The name, priority and stack of a thread are given by the program, in the
  files of its node (CPP-10). Values:
  - board, the manager of TIM5: `configMAX_PRIORITIES - 1`, `act::os::ThreadStack<1024>`;
  - board, `imu`: `configMAX_PRIORITIES - 2`, `ThreadStack<4096>`;
  - board, `baro`: `configMAX_PRIORITIES - 3`, `ThreadStack<4096>`;
  - board, `datalink`: `configMAX_PRIORITIES - 3`, `ThreadStack<4096>`;
  - module, `TimerManager`: `configMAX_PRIORITIES - 3`, `ThreadStack<3072>`;
  - module, `datalink`: `configMAX_PRIORITIES - 5`, `ThreadStack<3584>`;
  - Linux: `{.name = "timers"}` and `{.name = "datalink"}`.
- Not touched: `act_logger`, `act_stream`, the receive tasks of the links,
  `cpp/app/sandbox` (local, not committed).
- Before each commit: `scripts/lint-cpp.sh` when the task touched C++,
  `scripts/lint-markdown.sh` when it touched Markdown; both report no issue.
- Repository text in English (R-1). Commits in Conventional Commits
  (CONTRIB-1), made by path on `feat/act-bricks`, ending with
  `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
- Commands, from the repository root: build `scripts/build.sh <preset>
  [<target>]`; unit tests `cd cpp && ctest --preset linux [-R <regex>]`;
  lint `scripts/lint-cpp.sh`, `scripts/lint-markdown.sh`,
  `scripts/lint-message-ids.sh`. The build of every preset is:

  ```sh
  scripts/build.sh linux && scripts/build.sh stm32f405 && scripts/build.sh esp32c3 &&
      scripts/build.sh esp32c3 esp32c3-board-check
  ```

  The last one builds the board check of the module, out of the build of
  every target.

## Review Focus

- **A wake-up refused by a full queue** (`imu` data ready): the flag that
  keeps one in the queue is cleared, so the next one is posted and the
  component does not stall. Test in Task 4.
- **A wake-up posted while the handler of `datalink` runs**: one more turn,
  never none, never two. Tests in Task 7.
- **A time of Gazebo that goes back, or that comes after `stop()`**:
  nothing is called and the clock does not move. Tests in Task 3.
- **A call of a timer already taken by a pass when the timer is stopped or
  started again**: dropped by `imu`, `baro` and `wifi`. Tests in Tasks 4,
  5, 6.
- **The end of a Linux program while the tick of `datalink` runs**: the
  manager stops, then its object, then both are destroyed, and nothing
  calls a destroyed object. Test in Task 7.

## The order, and what lives beside what

| Task | Delivers                                               | Builds on |
| ---- | ------------------------------------------------------ | --------- |
| 1    | The libraries and the settings of each node            | -         |
| 2    | `time::Clocks`, the manager of the board, timer checks | 1         |
| 3    | The logical clock of `sim` on `ManualTimerManager`     | 1         |
| 4    | `imu` on an active object and `act_timer`              | 2         |
| 5    | `baro`, the same                                       | 2         |
| 6    | `wifi` on `act_timer`                                  | 2         |
| 7    | `datalink`: the lock, the wake-up, every program       | 2, 3      |
| 8    | `i2c`: the guard, under conditions                     | 1         |
| 9    | The old `time` removed; `diag` on `time::Clocks`       | 3-8       |
| 10   | ADR-0006 and the docs that are not of a component      | 9         |
| 11   | The whole branch checked                               | 10        |

From Task 2 to Task 8, the old `TimeManager` with its clock drivers still
runs beside the new managers: `diag` reads it until Task 9. On the board,
the old drivers keep TIM5 channels 1 and 2; the manager of the board takes
channel 3. In each unit test fixture of those tasks, the old
`ManualClockDriver`s stay only for the `TimeManager` that `diag` is given.

---

### Task 1: The libraries and the settings of each node

**Files:**

- Modify: `libs/ACT-Cpp-Packages` (submodule, to `4b5e285`)
- Modify: `cpp/CMakeLists.txt`
- Modify: `cpp/node/linux/node.cmake`, `cpp/node/stm32f405/node.cmake`, `cpp/node/esp32c3/node.cmake`
- Modify: `cpp/node/stm32f405/freertos/FreeRTOSConfig.h`
- Modify: `cpp/node/esp32c3/sdkconfig.defaults`
- Modify: `cpp/lib/time/CMakeLists.txt`
- Modify, if a command or a setting they name changes: `docs/process/setup.md`, `docs/process/build.md`

**Interfaces:**

- Produces: the CMake targets `act_os`, `act_ao`, `act_timer` on every
  node; `quadrille-time` links `act_timer` PUBLIC, so every library of
  `cpp/` that links `quadrille-time` sees `act_timer/*.hpp`,
  `act_os/*.hpp`; `act_ao` is linked by each library that uses it.

- [ ] **Step 1: Move the submodule**

  Run: `git -C libs/ACT-Cpp-Packages checkout 4b5e285 && git -C libs/ACT-Cpp-Packages log -1 --format=%h`
  Expected: `4b5e285`.

- [ ] **Step 2: Set the port in each node file**

  `set(ACT_OS_PORT act_os_std)` in the Linux node, `act_os_freertos` in the
  board's, `act_os_espidf` in the module's, after `idf_build_process()`.
  A plain variable: the library's `CMakeLists.txt` sets CMP0126 NEW, so it
  wins over the library's cache default. One comment line each: why this
  port.

- [ ] **Step 3: Add the libraries after `act_foundation` in `cpp/CMakeLists.txt`**

  ```cmake
  add_subdirectory(../libs/ACT-Cpp-Packages/lib/act_os libs/act_os)
  add_subdirectory(../libs/ACT-Cpp-Packages/lib/act_ao libs/act_ao)
  add_subdirectory(../libs/ACT-Cpp-Packages/lib/act_timer libs/act_timer)
  ```

  In `cpp/lib/time/CMakeLists.txt`, `quadrille-time` links `act_timer`
  PUBLIC.

- [ ] **Step 4: The settings of the kernels**

  `FreeRTOSConfig.h`: the four values of Global Constraints, each with a
  comment naming `act_os`. `sdkconfig.defaults`: the two lines of Global
  Constraints, with a comment: 1000 Hz, so that a timer of `datalink`
  every 10 ms is late by 1 ms at most, not 10.

  ESP-IDF reads `sdkconfig.defaults` only into a new `sdkconfig`: remove
  `cpp/build/esp32c3` before the build.

- [ ] **Step 5: Build every preset**

  Run: the build of every preset (Global Constraints).
  Expected: each succeeds, and `grep -E "CONFIG_FREERTOS_HZ=|NOTIFICATION_ARRAY_ENTRIES=" cpp/build/esp32c3/sdkconfig`
  prints `1000` and `2`.

  If `act_foundation` at `4b5e285` breaks the code of `cpp/` (its strings
  of `LogsLevel` are now `std::string_view`), fix the callers. If the
  board fails to link on `__dso_handle`, add `-fno-use-cxa-atexit` to the
  C++ options of the board node, with a comment that cites the README of
  `act_os`.

- [ ] **Step 6: Run the unit tests**

  Run: `cd cpp && ctest --preset linux`
  Expected: every test passes, as before.

- [ ] **Step 7: Commit**

  `build: ACT-Cpp-Packages at 4b5e285, with act_os, act_ao and act_timer on every node`

---

### Task 2: `time::Clocks`, the manager of the board, and the board checks of the timers

**Files:**

- Modify: `cpp/lib/time/include/time/types/clocks.hpp`
- Modify: `cpp/lib/time/include/time/stm32f405/tim5_counter.hpp`, `cpp/lib/time/src/stm32f405/tim5_counter.cpp`
- Create: `cpp/lib/time/include/time/stm32f405/tim5_timer_manager.hpp`, `cpp/lib/time/src/stm32f405/tim5_timer_manager.cpp`
- Modify: `cpp/lib/time/CMakeLists.txt`
- Rewrite: `cpp/lib/time/tests/stm32f405/main.cpp`, `cpp/lib/time/tests/stm32f405/check.gdb`
- Rewrite: `cpp/lib/time/tests/esp32c3/time_check.cpp`, `time_check.hpp`
- Modify: `cpp/check/esp32c3/main.cpp`
- Modify: `docs/architecture/components/time.md`

**Interfaces:**

- Consumes: `act::timer::AbsTimerManager` (protected `AbsTimerManager(os::Clock::duration precision)`,
  `runDue()`, `nextDeadline()` returning `Clock::time_point::max()` when no
  timer runs; pure virtual `readClock()`, `wake()`, `isPassThread()`),
  `act::os::Thread`, `act::os::Notification`, `act::os::ThreadConfig`.
- Produces:

  ```cpp
  namespace quadrille::time
  {
  /** @brief The timer managers of a component: it names the clock of each use */
  struct Clocks
  {
      act::timer::AbsTimerManager &system;
      act::timer::AbsTimerManager &logical;
  };

  class Tim5TimerManager final : public act::timer::AbsTimerManager, private AbsCompareListener
  {
    public:
      Tim5TimerManager(Tim5Counter &counter, Tim5Counter::Channel channel);
      /** @brief Start the counter, give it the channel, start the thread of the passes */
      void start(const act::os::ThreadConfig &config);
  };
  } // namespace quadrille::time
  ```

  `Tim5Counter::Channel::CH3`, `CHANNEL_COUNT` 3.
  `time::runBoardCheck(act::timer::AbsTimerManager &timers)` on the module.

- [ ] **Step 1: `time::Clocks`**

  Add it to `clocks.hpp`, beside the old types that Task 9 removes.

- [ ] **Step 2: Channel 3 of TIM5**

  `CH3` in `Tim5Counter::Channel`, its match enabled in `start()` with the
  other two, armed by `armCompare()`, and handled in `onInterrupt()`, as
  `CH1` and `CH2` are.

- [ ] **Step 3: Write `Tim5TimerManager`**

  - Precision 1 µs. `readClock()` is `act::os::Clock::time_point{m_counter.now()}`:
    callable from an interrupt.
  - `wake()` and `onCompare()` notify an `act::os::Notification`;
    `isPassThread()` is `isCurrent()` of its `act::os::Thread`.
  - `start()` runs `m_thread.start(config, [this] { run(); })`.
  - The loop, which the interface does not fix:

    ```cpp
    for (;;)
    {
        m_notification.wait();
        for (;;)
        {
            runDue();
            const act::os::Clock::time_point next = nextDeadline();
            if (next == act::os::Clock::time_point::max())
            {
                break;
            }
            m_counter.armCompare(m_channel,
                                 static_cast<std::uint32_t>(next.time_since_epoch().count()));
            if (readClock() < next)
            {
                break;
            }
        }
    }
    ```

    With no timer running, the channel is not armed again: it matches once
    per turn of the counter, 71 minutes, and that pass finds nothing, as
    the driver of today allows. A deadline more than 71 minutes ahead
    matches early the same way, and the pass arms it again.

  `quadrille-time-stm32f405` builds the file and links `act_timer`.

- [ ] **Step 4: Rewrite the board check of the timers, on the board**

  `cpp/lib/time/tests/stm32f405/main.cpp` makes a static
  `Tim5TimerManager` on `CH3`, started before the scheduler with the
  values of Global Constraints, and fills:

  ```cpp
  struct Results
  {
      std::uint32_t done;               ///< 1 once every result is in
      std::uint32_t nowSamples;         ///< Kept from today: reads of now() across the overflow
      std::uint32_t nowBackwardSteps;   ///< Kept from today: must be 0
      std::uint32_t nowOverflowSeen;    ///< Kept from today: must be 1
      std::uint32_t earlyCalls;         ///< Calls before their deadline, every timer: must be 0
      std::uint32_t maxLateUs;          ///< The latest call, but the past deadline: under 100
      std::uint32_t periodicCalls;      ///< A 10 ms periodic timer, stopped after 1 s: 100
      std::uint32_t missedPeriods;      ///< Of that timer: 0
      std::int32_t pastDeadlineLateUs;  ///< A 1 ms timer started in a call that then stays busy
                                        ///< 2 ms: about 1000, not 71 minutes
      std::int32_t firstTimerDelayUs;   ///< With a 1 s timer running, a 2 ms one started from a
                                        ///< task: about 2000, not 1 s
  };
  ```

  `check.gdb` says what is expected, as today.

- [ ] **Step 5: Rewrite the board check of the timers, on the module**

  `time::runBoardCheck(act::timer::AbsTimerManager &timers)` checks the
  same items, but the overflow ones, on the `TimerManager` of the library,
  and prints each with its expected value: `maxLateUs` under 2000 there
  (a tick of 1 ms, plus the scheduling). `cpp/check/esp32c3/main.cpp`
  makes a static `act::timer::TimerManager`, starts it first in
  `app_main()` with the values of Global Constraints, and gives it to the
  check. `time-esp32c3-check` links `act_timer` in place of the driver.

- [ ] **Step 6: Build**

  Run: the build of every preset (Global Constraints).
  Expected: each succeeds. The checks run on the bench, in Task 11.

- [ ] **Step 7: Update `time.md`**

  The managers of each program (the table of the spec), `time::Clocks`,
  and the manager of the board. What still goes in Task 9 is left as it
  is.

- [ ] **Step 8: Commit**

  `feat(time): the timer manager of the board on TIM5, and time::Clocks`

---

### Task 3: The logical clock of `sim` on a `ManualTimerManager`

**Files:**

- Modify: `cpp/lib/sim/include/sim/services/sim_manager.hpp`, `cpp/lib/sim/src/services/sim_manager.cpp`
- Modify: `cpp/lib/sim/CMakeLists.txt`
- Test: `cpp/lib/sim/tests/test_sim_manager.cpp`
- Modify: `cpp/app/flight-controller/sim/main.cpp`
- Modify: `docs/architecture/components/sim.md`

**Interfaces:**

- Consumes: `act::timer::ManualTimerManager` (`setNow(time_point)`,
  `advance(duration)`, `now()`).
- Produces:

  ```cpp
  /** @brief The timers of the logical clock: the time of Gazebo */
  [[nodiscard]] act::timer::AbsTimerManager &logicalTimers();
  /** @brief Take no more time from Gazebo; returns once a time being taken is done */
  void stop();
  ```

  `logicalClockDriver()` stays until Task 9.

- [ ] **Step 1: Write the failing tests**

  With the fixture's way of publishing a clock of Gazebo, and a wait that
  polls up to 2 s for the calls, which come from the thread of the
  transport:

  ```cpp
  TEST_F(SimManagerTest, TheLogicalTimersStartAtTheFirstTimeOfGazebo)
  // publish 5 s, init(): logicalTimers().now().time_since_epoch() == 5s

  TEST_F(SimManagerTest, ATimeThatMovesOnCallsEachDeadlineInTheWay)
  // init() at 0, a 10 ms periodic timer that records now() at each call, publish 35 ms:
  // the calls see 10 ms, 20 ms, 30 ms, in this order

  TEST_F(SimManagerTest, ATimeThatGoesBackCallsNothing)
  // init() at 100 ms, a 10 ms once timer, publish 50 ms: no call, now() still 100 ms;
  // publish 110 ms: one call

  TEST_F(SimManagerTest, NoTimeIsTakenAfterStop)
  // init() at 0, stop(), publish 1 s: now() still 0
  ```

  The timer's callback captures the fixture only, and records under a
  mutex.

- [ ] **Step 2: Run them to see them fail**

  Run: `scripts/build.sh linux` then `cd cpp && ctest --preset linux -R SimManagerTest`
  Expected: the build fails: `logicalTimers` and `stop` are not members.

- [ ] **Step 3: Implement**

  `SimManager` owns an `act::timer::ManualTimerManager`, a `std::mutex`,
  and whether it has a time and is stopped. `onClock()`, under the mutex:
  nothing once stopped; the driver of today as today; then `setNow()` at
  the first time, `advance()` by the difference at a later one, nothing at
  an earlier one. The mutex is the answer to the spec's "two calls of
  `advance()` overlapping". `stop()` takes the mutex and marks it stopped.
  `quadrille-sim` links `act_timer`.

- [ ] **Step 4: Run the tests**

  Run: `cd cpp && ctest --preset linux -R "SimManagerTest|GazeboClockDriverTest"`
  Expected: all pass.

- [ ] **Step 5: The program stops the clock first**

  `flight-controller-sim` calls `sim.stop()` first when it stops, before
  `datalink.stop()`.

- [ ] **Step 6: Update `sim.md`, then commit**

  `feat(sim): the logical clock of the simulation on a ManualTimerManager`

---

### Task 4: `imu` on an active object and `act_timer`

**Files:**

- Create: `cpp/lib/imu/include/imu/types/imu_event.hpp`
- Modify: `cpp/lib/imu/include/imu/services/imu_manager.hpp`, `cpp/lib/imu/src/services/imu_manager.cpp`
- Modify: `cpp/lib/imu/include/imu/constants/imu_timings.hpp`, `cpp/lib/imu/include/imu/models/imu_data.hpp`
- Delete: `cpp/lib/imu/include/imu/services/abs_imu_driver.hpp`, `abs_imu_driver_listener.hpp`,
  `cpp/lib/imu/include/imu/stm32f405/freertos_imu_driver.hpp`, `cpp/lib/imu/src/stm32f405/freertos_imu_driver.cpp`,
  `cpp/lib/imu/tests/manual_imu_driver.hpp`
- Modify: `cpp/lib/imu/CMakeLists.txt`
- Test: `cpp/lib/imu/tests/test_imu_manager.cpp`
- Modify: `cpp/lib/imu/tests/stm32f405/main.cpp` and the expected values of its check
- Modify: `docs/architecture/components/imu.md`

**Interfaces:**

- Consumes: `time::Clocks`, `time::Tim5TimerManager` (Task 2);
  `act::ao::AbsActiveObject<T>::postEvent()`, `AbsActiveObjectHandler<T>`
  (`onStart()`, `handle(const T &)`), `ManualActiveObject<T>(capacity)`
  (`start(handler)`, `runUntilIdle()`, `pending()`, `refusedCount()`),
  `act::timer::Timer` (`startOnce`, `stop`, `isCurrent(StartId)`),
  `ACT_OS_ASSERT` of `act_os/assert.hpp`.
- Produces:

  ```cpp
  namespace quadrille::imu
  {
  struct ImuStart {};
  struct ImuStepDone { StepResult result; std::uint32_t step; };
  struct ImuDataReady {};
  struct ImuStepDeadline { act::timer::Timer::StartId start; };
  struct ImuWatchdog { act::timer::Timer::StartId start; };
  struct ImuRetry { act::timer::Timer::StartId start; };
  using ImuEvent =
      std::variant<ImuStart, ImuStepDone, ImuDataReady, ImuStepDeadline, ImuWatchdog, ImuRetry>;

  class ImuManager : public act::foundation::AbsManager,
                     public act::ao::AbsActiveObjectHandler<ImuEvent>,
                     private AbsImuBackendListener
  {
    public:
      /** @brief Two of each kind: the call of a timer stopped since, and the current one */
      static constexpr std::size_t QUEUE_CAPACITY = 2 * std::variant_size_v<ImuEvent>;
      ImuManager(time::Clocks clocks,
                 diag::DiagManager &diag,
                 act::ao::AbsActiveObject<ImuEvent> &events,
                 AbsImuBackend &backend,
                 AbsImuListener &listener);
      bool init() override;   // posts ImuStart, then starts the backend; false if it did not start
      [[nodiscard]] std::uint32_t missedSamples() const;
  };
  } // namespace quadrille::imu
  ```

  With `static_assert(QUEUE_CAPACITY >= std::variant_size_v<ImuEvent> + 1)`:
  one of each kind, plus the one handled, as the spec asks. The sample
  time of `ImuData` and the timings are `act::os::Clock::time_point` and
  `act::os::Clock::duration`. A program declares
  `act::ao::ActiveObject<imu::ImuEvent, imu::ImuManager::QUEUE_CAPACITY>`.

- [ ] **Step 1: Move the fixture to the new objects**

  Two `act::timer::ManualTimerManager` for the clocks,
  `act::ao::ManualActiveObject<ImuEvent> m_events{ImuManager::QUEUE_CAPACITY}`,
  `m_events.start(m_manager)` in `SetUp()`, `pump()` is
  `m_events.runUntilIdle()`. `m_system.advance()` and
  `m_logical.advance()` keep their meaning. The old `ManualClockDriver`s
  stay for the `TimeManager` of `diag` only.

  `InitStartsTheDriverThenTheBackend` becomes
  `InitPostsTheStartThenStartsTheBackend`; `InitFailsWithoutATask` goes:
  the start of the object is the program's.

- [ ] **Step 2: Write the new failing tests**

  ```cpp
  TEST_F(ImuManagerTest, AWatchdogCallOfAStartStoppedSinceIsDropped)
  {
      measuring();
      // The pass has taken the watchdog when a sample restarts it.
      m_logical.beforeNextCall([this] { sample(StepResult::OK); });
      m_logical.advance(WATCHDOG);
      pump();
      EXPECT_EQ(m_listener.data.back().state, ImuState::MEASURING);
      EXPECT_EQ(linesWith({"WARN", "lost"}), 0U);
  }
  ```

  A second fixture whose `ManualActiveObject` holds 1 message:

  ```cpp
  TEST_F(ImuManagerSmallQueueTest, ADataReadyRefusedIsPostedAtTheNextOne)
  // init(): ImuStart fills the queue; fireDataReady(): refused, refusedCount() == 1;
  // pump, end the probe and the configure (configured()); fireDataReady(): posted,
  // pump: m_backend.reads == 1
  ```

- [ ] **Step 3: Run them to see them fail**

  Run: `scripts/build.sh linux` then `cd cpp && ctest --preset linux -R "ImuManager"`
  Expected: the build fails on the new constructor.

- [ ] **Step 4: Implement**

  - The interrupts. `onDataReady()`: the latch of two words as today, from
    `m_clocks.logical.now()`, then `ImuDataReady` posted unless one waits
    (an `std::atomic<bool>` set by `exchange(true)`); a refused post clears
    it, and the object counts it. `onStepDone()`: posts
    `ImuStepDone{result, m_step}`, `m_step` an `std::atomic<std::uint32_t>`
    the handler increments before each step it calls.
  - The three timers post their `StartId`. A post that must not be lost
    is checked with `ACT_OS_ASSERT`.
  - `handle()` visits the event in the order it came: a timer message
    whose `isCurrent()` is false is dropped; a step done whose `step` is
    not the current one is dropped, as `abortStep()` drops it today; a data
    ready clears its flag first. Then the `take...()` of today.
  - `quadrille-imu` links `act_ao`; the board target loses the driver.

- [ ] **Step 5: Run the tests**

  Run: `cd cpp && ctest --preset linux -R "Imu"`
  Expected: all pass, the 16 kept and the 2 new.

- [ ] **Step 6: The board check**

  `imu-board-check` makes a static `Tim5TimerManager` on `CH3` and the
  object of `imu` with the values of Global Constraints, given
  `time::Clocks{.system = timers, .logical = timers}`. It starts the object
  once `init()` succeeded, then the manager, then the scheduler. The stack
  left is read by `uxTaskGetStackHighWaterMark(nullptr)` in its listener,
  which runs in the task of the object. Its expected values gain: two
  samples in a row about 1000 µs apart.

  Run: `scripts/build.sh stm32f405`
  Expected: succeeds.

- [ ] **Step 7: Update `imu.md`, then commit**

  `refactor(imu): an active object and the timers of act_timer, in place of the driver`

---

### Task 5: `baro` on an active object and `act_timer`

**Files:**

- Create: `cpp/lib/baro/include/baro/types/baro_event.hpp`
- Modify: `cpp/lib/baro/include/baro/services/baro_manager.hpp`, `cpp/lib/baro/src/services/baro_manager.cpp`
- Modify: `cpp/lib/baro/include/baro/constants/baro_timings.hpp`, `cpp/lib/baro/include/baro/models/baro_data.hpp`
- Delete: the four drivers of `baro` (`abs_baro_driver.hpp`, `abs_baro_driver_listener.hpp`,
  `freertos_baro_driver.hpp/.cpp`, `tests/manual_baro_driver.hpp`)
- Modify: `cpp/lib/baro/CMakeLists.txt`
- Test: `cpp/lib/baro/tests/test_baro_manager.cpp`
- Modify: `cpp/lib/baro/tests/stm32f405/main.cpp` and its expected values
- Modify: `docs/architecture/components/baro.md`

**Interfaces:**

- Consumes: as Task 4.
- Produces:

  ```cpp
  struct BaroStart {};
  struct BaroStepDone { StepResult result; std::uint32_t step; };
  struct BaroReadDue { act::timer::Timer::StartId start; };
  struct BaroStepDeadline { act::timer::Timer::StartId start; };
  struct BaroRetry { act::timer::Timer::StartId start; };
  using BaroEvent = std::variant<BaroStart, BaroStepDone, BaroReadDue, BaroStepDeadline, BaroRetry>;

  // BaroManager: public AbsActiveObjectHandler<BaroEvent>
  static constexpr std::size_t QUEUE_CAPACITY = 2 * std::variant_size_v<BaroEvent>;
  BaroManager(time::Clocks clocks,
              diag::DiagManager &diag,
              act::ao::AbsActiveObject<BaroEvent> &events,
              /* the other parameters of today, after the driver */);
  ```

  The same `static_assert` as `imu`. `READ_PERIOD` is a periodic timer of
  `clocks.logical`; the step deadline and the retry are of `clocks.system`.

- [ ] **Step 1: Move the fixture, as in Task 4**

  `InitStartsTheDriverThenProbes` becomes `InitPostsTheStartThenProbes`;
  the test of a driver that does not start goes.

- [ ] **Step 2: Write the failing test**

  ```cpp
  TEST_F(BaroManagerTest, AStepDeadlineCallOfAStepEndedSinceIsDropped)
  {
      ASSERT_TRUE(m_manager.init());
      pump();
      // The pass has taken the deadline when the probe ends.
      m_system.beforeNextCall([this] { m_backend.finish(StepResult::OK); pump(); });
      m_system.advance(STEP_DEADLINE);
      pump();
      EXPECT_EQ(m_backend.aborts, 0U);
  }
  ```

  With the names of the fake backend of `baro`.

- [ ] **Step 3: Run it to see it fail; implement as in Task 4; run the tests**

  Run: `cd cpp && ctest --preset linux -R "Baro"`
  Expected: all pass.

- [ ] **Step 4: The board check**

  `baro-board-check` as `imu-board-check` in Task 4, Step 6, with the
  priority and stack of `baro`.

  Run: `scripts/build.sh stm32f405`
  Expected: succeeds.

- [ ] **Step 5: Update `baro.md`, then commit**

  `refactor(baro): an active object and the timers of act_timer, in place of the driver`

---

### Task 6: `wifi` on `act_timer`

**Files:**

- Modify: `cpp/lib/wifi/include/wifi/services/wifi_manager.hpp`, `cpp/lib/wifi/src/services/wifi_manager.cpp`
- Test: `cpp/lib/wifi/tests/test_wifi_manager.cpp`
- Modify: `cpp/lib/wifi/tests/esp32c3/wifi_check.cpp`, `wifi_check.hpp`, `cpp/check/esp32c3/main.cpp`
- Modify: `cpp/app/gateway/main.cpp`
- Modify: `docs/architecture/components/wifi.md`

**Interfaces:**

- Consumes: `time::Clocks`; the `TimerManager` of `check/esp32c3/main.cpp` (Task 2).
- Produces: `WifiManager(time::Clocks clocks, diag::DiagManager &diag, /* the rest of today */)`;
  `RECONNECT_DELAY`, in `wifi_manager.hpp`, an `act::os::Clock::duration`.
  `m_rejoin` is an `act::timer::Timer` of `clocks.system`, whose callback
  `rejoin(StartId start)` asks a join only if `m_rejoin.isCurrent(start)`.

- [ ] **Step 1: Write the failing test**

  ```cpp
  TEST_F(WifiManagerTest, ARejoinCallOfAStartStoppedSinceAsksNoJoin)
  // init(), connected, disconnected: the rejoin runs; joins.size() == 1.
  // m_system.beforeNextCall: connected again, which stops the rejoin;
  // advance(RECONNECT_DELAY): joins.size() still 1
  ```

  The fixture's clocks become two `ManualTimerManager`.

- [ ] **Step 2: Run it to see it fail; implement; run the tests**

  Run: `cd cpp && ctest --preset linux -R "Wifi"`
  Expected: all pass.

- [ ] **Step 3: The gateway and the check of the module**

  `gateway` makes a static `act::timer::TimerManager`, starts it first in
  `app_main()` with the values of Global Constraints, and gives
  `time::Clocks{timers, timers}` to `wifi`. The check of `wifi` gets the
  one of `check/esp32c3/main.cpp`.

  Run: `scripts/build.sh esp32c3 && scripts/build.sh esp32c3 esp32c3-board-check`
  Expected: succeeds.

- [ ] **Step 4: Update `wifi.md`, then commit**

  The risk of the window between `isCurrent()` and the join goes to its
  risks.

  `refactor(wifi): the countdown of the rejoin on act_timer`

---

### Task 7: `datalink`: the lock, the wake-up, and every program

**Files:**

- Create: `cpp/lib/datalink/include/datalink/types/datalink_wake_up.hpp`
- Modify: `cpp/lib/datalink/include/datalink/services/datalink_manager.hpp`, `cpp/lib/datalink/src/services/datalink_manager.cpp`
- Modify: every file of `cpp/lib/datalink/` that names `time::TimePoint`, `time::SystemClock` or `time::Duration`
- Delete: `abs_datalink_driver.hpp`, `abs_datalink_driver_listener.hpp`,
  `linux/thread_datalink_driver.*`, `stm32f405/freertos_datalink_driver.*`,
  `esp32c3/esp_datalink_driver.*`, `tests/manual_datalink_driver.hpp`,
  `tests/test_thread_datalink_driver.cpp`
- Modify: `cpp/lib/datalink/CMakeLists.txt`
- Test: `cpp/lib/datalink/tests/` (the fixture, `test_datalink_manager.cpp`,
  `test_datalink_services.cpp`, the tests on real threads, `test_udp_link.cpp`)
- Modify: the checks of `datalink` (`tests/stm32f405`, `tests/esp32c3`, `tests/linux`)
- Modify: `cpp/app/flight-controller/board/main.cpp`, `cpp/app/flight-controller/sim/main.cpp`,
  `cpp/app/backend/main.cpp`, `cpp/app/gateway/main.cpp`, `cpp/check/stm32f405/main.cpp`,
  `cpp/check/linux/discovery_check.cpp`, `cpp/check/esp32c3/main.cpp`
- Modify: `docs/architecture/components/datalink.md`

**Interfaces:**

- Consumes: `time::Clocks`, `Tim5TimerManager` (Task 2), `sim.logicalTimers()`
  (Task 3), `act::os::Mutex` (`lock`, `try_lock`, `unlock`; on Linux it
  asserts when the same thread takes it twice).
- Produces:

  ```cpp
  struct DatalinkWakeUp {};

  // DatalinkManager: public AbsActiveObjectHandler<DatalinkWakeUp>
  static constexpr std::size_t QUEUE_CAPACITY = 2; ///< The turn that runs, and one wake-up
  DatalinkManager(time::Clocks clocks,
                  time::TimeManager &time,          // the display offset only
                  diag::DiagManager &diag,
                  act::ao::AbsActiveObject<DatalinkWakeUp> &thread,
                  std::span<const LinkConfig> links,
                  NodeIdentity self,
                  DatalinkStorage storage);
  ```

  `init()` checks and starts the links as today, then, where it starts
  the driver today, nothing: it starts the tick (`startPeriodic(TICK_PERIOD)`
  on `clocks.system`, whose callback wakes up) and wakes up once, so that
  the first turn starts the layers. "The thread did not start" is no
  longer a failure of `init()`: it is the program's. `stop()`
  stops the tick and the links; the program then stops the object. The
  time types of `datalink` are `act::os::Clock::time_point` and
  `act::os::Clock::duration`.

- [ ] **Step 1: Move the fixture and the tests**

  Each node of the fixture has a
  `act::ao::ManualActiveObject<DatalinkWakeUp> thread{DatalinkManager::QUEUE_CAPACITY}`
  in place of its driver: `runPending()` is `runOne()`, `isPending()` is
  `pending() > 0`. The clocks are two `ManualTimerManager`.

  The checks of the lock, without `isLocked()`:

  - the lock is released around a call out: the call out calls
    `m_drone.manager.counters()`, which takes the lock, and so asserts if
    it is held;
  - the lock is held around `process()`: there, a
    `std::async(std::launch::async, [this] { return m_drone.manager.counters(); })`
    is not ready after `wait_for(10ms)`.

  The tests on real threads use an `act::timer::TimerManager` and an
  `act::ao::ActiveObject<DatalinkWakeUp, DatalinkManager::QUEUE_CAPACITY>`.

- [ ] **Step 2: Write the new failing tests**

  ```cpp
  TEST_F(DatalinkFixture, WakeUpsBeforeATurnMakeOneTurn)
  // two runLocked() before the object runs: thread.pending() == 1

  TEST_F(DatalinkFixture, AWakeUpDuringATurnMakesOneMoreTurn)
  // a service's process() calls runLocked(): after runOne(), pending() == 1;
  // runOne(): one more process(); then pending() == 0

  TEST_F(DatalinkFixture, TheTickWakesUpEachPeriod)
  // settle(), then m_system.advance(TICK_PERIOD): pending() == 1

  TEST(DatalinkThreads, StopsWhileTheTickRuns)
  // a real TimerManager and ActiveObject: init(), start the object, 50 ms,
  // manager.stop(), thread.stop(), destroy the manager then the object: returns, no assertion
  ```

- [ ] **Step 3: Run them to see them fail**

  Run: `scripts/build.sh linux` then `cd cpp && ctest --preset linux -R "Datalink|Link|Reliable|Udp|Board"`
  Expected: the build fails on the new constructor.

- [ ] **Step 4: Implement**

  - `act::os::Mutex m_mutex`; the guard of today and the one that releases
    it around a call out take it, under the same rules.
  - The wake-up: an `std::atomic<bool>` set by `exchange(true)`, a post
    only when it was false, cleared when a post is refused; `handle()`
    clears it, then runs the turn of today.
  - The tick: an `act::timer::Timer` whose callback wakes up.
  - `quadrille-datalink` links `act_ao`; the drivers leave the CMake.

- [ ] **Step 5: Run the tests**

  Run: `cd cpp && ctest --preset linux`
  Expected: all pass.

- [ ] **Step 6: The programs**

  Each program declares the object of `datalink` before its manager, so it
  is destroyed after it, and starts it once `init()` succeeded:

  - board: a static `Tim5TimerManager` on `CH3`, started in `main()` before
    the scheduler; the object started in the start-up task once the
    manager is built and its `init()` succeeded;
  - module: the object started in `app_main()` after `init()`, the
    `TimerManager` from Task 6;
  - Linux: a `TimerManager` first, in a `try`; the object after `init()`,
    in a `try`; at the end `datalink.stop()`, then `thread.stop()`, in
    `flight-controller-sim` after `sim.stop()`. Its logical clock is
    `sim.logicalTimers()`, the system one the `TimerManager`.

  The checks of `datalink` read the stack of the object from a call that
  runs in its task (a service's `process()`), with
  `uxTaskGetStackHighWaterMark(nullptr)`.

  Run: the build of every preset (Global Constraints).
  Expected: each succeeds.

- [ ] **Step 7: Update `datalink.md`, then commit**

  "The thread and the lock": the object, its wake-up, the `Mutex`, who
  starts and stops what.

  `refactor(datalink): an active object and act::os::Mutex, in place of the drivers`

---

### Task 8: `i2c`: the guard, under the conditions of the spec

**Files:**

- Read: `cpp/lib/i2c/src/services/shared_i2c_bus.cpp`, `I2c1Bus` and its raise of BASEPRI
- Modify, if both conditions hold: `cpp/lib/i2c/` (the guard and its users),
  `cpp/lib/i2c/tests/`, and the programs that give the guard
- Modify: `docs/architecture/components/i2c.md`

**Interfaces:**

- Produces, if replaced: `act::os::CriticalSection &` in place of
  `AbsBusGuard &`, given by the program; else nothing changes.

- [ ] **Step 1: Check the two conditions**

  1. The guard is never taken inside itself, nor inside the raise of
     BASEPRI of `I2c1Bus`, nor the other way round.
  2. Nothing posts, notifies, or starts or stops a timer while it is held:
     the call to the listener comes after `exit()`, and so must every
     other call out.

  Write what each `enter()` site does, with its line.

- [ ] **Step 2a: Both hold: replace the guard**

  `AbsBusGuard`, `BasepriBusGuard` and `FakeBusGuard` go. The tests keep
  their intent: the listener is called with the section free, which they
  check by taking it there (the Linux port asserts if it is held), and the
  balance of the guard is the port's own check.

- [ ] **Step 2b: One does not hold: keep the guard**

  Nothing changes in the code. `i2c.md` says which condition fails, where.

- [ ] **Step 3: Run the tests, build, update `i2c.md`, commit**

  Run: `cd cpp && ctest --preset linux -R "I2c|Shared|Bmp581"` and `scripts/build.sh stm32f405`
  Expected: all pass, the build succeeds.

  `refactor(i2c): the guard of the shared bus on act::os::CriticalSection`,
  or `docs(i2c): why the guard of the shared bus stays`.

---

### Task 9: The old `time` removed; `diag` on `time::Clocks`

**Files:**

- Delete, in `cpp/lib/time/`: `AbsClockDriver`, `AbsWakeUpListener`, `ClockService`,
  `ScheduledCall`, `Timer`, `Timeout` and what only they use; `SteadyClockDriver`,
  `FreeRtosClockDriver`, `EspTimerClockDriver`; `tests/manual_clock_driver.hpp`,
  `test_steady_clock_driver.cpp`, `test_timeout.cpp`, `test_timer.cpp`
- Delete: `cpp/lib/sim/` `GazeboClockDriver`, `test_gazebo_clock_driver.cpp`; `SimManager::logicalClockDriver()`
- Modify: `cpp/lib/time/include/time/services/time_manager.hpp`, `src/services/time_manager.cpp`,
  `tests/test_time_manager.cpp`, `include/time/types/clocks.hpp`, `CMakeLists.txt`
- Modify: `Tim5Counter`: channels 1 and 2 go
- Create: `cpp/lib/time/include/time/linux/display_offset_from_os.hpp`, `cpp/lib/time/src/linux/display_offset_from_os.cpp`
- Modify: `cpp/lib/diag/` (the manager, `log_stream`, `ground_log_writer`, `ground_log_sink`,
  `log_receiver`) and its tests
- Modify: every program and check that makes a clock driver or the old `TimeManager`
- Modify: every fixture that kept a `ManualClockDriver` for `diag`
- Modify: `rules/coding-rules/cpp.md` (CPP-22), `docs/architecture/components/time.md`,
  `docs/architecture/components/diag.md`, `docs/architecture/concepts.md` if it names what goes

**Interfaces:**

- Produces:

  ```cpp
  // time/types/clocks.hpp keeps Clocks and:
  using DisplayTime = std::chrono::sys_time<act::os::Clock::duration>;

  class TimeManager : public act::foundation::AbsManager
  {
    public:
      TimeManager() = default;
      bool init() override;
      [[nodiscard]] DisplayTime toDisplayTime(act::os::Clock::time_point systemTime) const;
      void setDisplayOffset(act::os::Clock::duration offset);
      [[nodiscard]] std::optional<act::os::Clock::duration> displayOffset() const;
  };

  /** @brief The display offset given by the OS: its time of Unix when `system` was at zero */
  [[nodiscard]] act::os::Clock::duration DisplayOffsetFromOs(const act::timer::AbsTimerManager &system);

  DiagManager(time::Clocks clocks, time::TimeManager &time, AbsLogSink &sink);
  ```

  `GroundLogSink` and `GroundLogWriter` take `time::Clocks` where they
  read a time, and the `TimeManager` where they need the display time.

- [ ] **Step 1: Move the tests first**

  `test_time_manager.cpp` keeps its display tests on the new API and
  loses `EachClockGivesTheTimeOfItsDriver`. A new
  `TEST(DisplayOffsetFromOs, IsTheTimeOfUnixAtTheZeroOfTheClock)`: with a
  started `TimerManager`, `DisplayOffsetFromOs(timers) + timers.now().time_since_epoch()`
  is within 10 ms of `system_clock::now().time_since_epoch()`. The tests
  of `diag` build their `DiagManager` from two `ManualTimerManager` and a
  `TimeManager`, and keep their assertions.

- [ ] **Step 2: Run them to see them fail; implement; run every test**

  Run: `scripts/build.sh linux` then `cd cpp && ctest --preset linux`
  Expected: all pass.

- [ ] **Step 3: Every program**

  The drivers and the old `TimeManager` go; `TimeManager timeManager;`,
  `DiagManager{clocks, timeManager, sink}`; on Linux,
  `timeManager.setDisplayOffset(time::DisplayOffsetFromOs(timers))`.

  Run: the build of every preset (Global Constraints).
  Expected: each succeeds, and this prints nothing:

  ```sh
  grep -rnE -e "ClockDriver|time::Timeout|time::Timer\b|createTime" \
      -e "SystemClock|LogicalClock|time::Duration|time::TimePoint" cpp/lib cpp/app cpp/check
  ```

- [ ] **Step 4: The docs and CPP-22**

  CPP-22: a duration on the logical clock is waited for with a timer of
  `act_timer` on `clocks.logical`, never computed from times read on that
  clock. `time.md`: what goes, as the spec says. `diag.md`, and
  `concepts.md` where a sentence names what goes.

- [ ] **Step 5: Commit**

  `refactor(time): the old clocks and countdowns removed; diag reads time::Clocks`

---

### Task 10: ADR-0006 and the docs that are not of a component

**Files:**

- Create: `docs/decisions/0006-the-threads-active-objects-and-timers-of-act-cpp-packages.md`
- Modify: `docs/architecture/technology.md`, `docs/architecture/logical-components.md`,
  `docs/process/setup.md` and `docs/process/build.md` if a command or a setting changed

- [ ] **Step 1: Write ADR-0006**

  In the shape of ADR-0004: the context, the approaches of the spec
  (the port of the module, the two clocks, the time of the board, the
  model of `datalink`), the choice, and its consequences, the risks of the
  spec among them.

- [ ] **Step 2: Answer the two TBDs of `technology.md`**

  The active object: `act_ao`, on `act_os` (`act_os_std`,
  `act_os_freertos`, `act_os_espidf`), cited to ADR-0006. The libraries of
  a board: `act_foundation`, `act_os`, `act_ao`, `act_timer`.
  `logical-components.md`: the responsibility of `time`.

- [ ] **Step 3: Lint, then commit**

  Run: `scripts/lint-markdown.sh`
  Expected: no issue.

  `docs: ADR-0006, and the active object and the libraries of a board in technology`

---

### Task 11: The whole branch checked

- [ ] **Step 1: Build every preset, from clean**

  Run: `rm -rf cpp/build`, then the build of every preset (Global Constraints).
  Expected: each succeeds.

- [ ] **Step 2: Unit tests and lint**

  Run: `cd cpp && ctest --preset linux`, then `scripts/lint-cpp.sh`,
  `scripts/lint-markdown.sh`, `scripts/lint-message-ids.sh`
  Expected: every test passes, every script reports no issue.

- [ ] **Step 3: The list for the bench**

  What only the owner can run, each with its command from
  `docs/process/setup.md` and the check's own notes, and its expected
  result: the board check of the timers on the board and on the module
  (Task 2); `imu-board-check` and `baro-board-check` (rates, failures,
  stacks, two samples about 1000 µs apart); the checks of `datalink` on
  the board and the module; the `gateway`; a simulated flight, paused then
  accelerated. Report it to the owner with what could not run here, and
  remind them of the risk of the spec: the authors of the library are to
  be told that `flight-controller sim` runs `ManualTimerManager`.
