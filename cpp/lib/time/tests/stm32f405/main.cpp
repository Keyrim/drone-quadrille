// The check of the timers on the flight controller board: the timer manager of TIM5, on the real
// chip. Its results are in `checkResults`, read with a debugger once `done` is set: check.gdb, next
// to this file, flashes the board, runs it and prints them.
//
// The scenarios follow each other, so that the busy call of one does not delay the calls of
// another:
// - from the start, a 10 ms periodic timer, across the overflow of the counter, stopped at 1005 ms
//   by the call of another timer;
// - at 1100 ms, a call that stays busy 2 ms, while a timer started with the others falls due 1 ms
//   into it: its deadline has passed when the thread of the passes arms the channel, and no
//   wake-up is pending, so the thread calls it only because it reads the time after the arming,
//   not 71 minutes later, when the channel matches;
// - at 1200 ms, a task starts a 1 s timer, then, 10 ms later, a 2 ms one: a start that makes its
//   timer the first one, while the thread waits for a later deadline. The 1 s call ends the check.

#include "time/stm32f405/tim5_counter.hpp"
#include "time/stm32f405/tim5_timer_manager.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <portmacro.h>
#include <projdefs.h>
#include <stm32f4xx.h>
#include <task.h>

#include <act_os/clock.hpp>
#include <act_os/thread.hpp>
#include <act_timer/abs_timer_manager.hpp>
#include <act_timer/timer.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>

namespace
{

using act::os::Clock;
using act::timer::Timer;
using quadrille::time::Tim5Counter;
using quadrille::time::Tim5TimerManager;
using std::chrono_literals::operator""ms;
using std::chrono_literals::operator""s;

/** @brief What the check measures; every time in microseconds */
struct Results
{
    std::uint32_t done;              ///< 1 once every result is in
    std::uint32_t nowSamples;        ///< Reads of now() across the overflow of the counter
    std::uint32_t nowBackwardSteps;  ///< Reads that went back: must be 0
    std::uint32_t nowOverflowSeen;   ///< 1 if the reads crossed the overflow: must be 1
    std::uint32_t earlyCalls;        ///< Calls before their deadline, every timer: must be 0
    std::uint32_t maxLateUs;         ///< The latest call, but the past deadline: under 100
    std::uint32_t periodicCalls;     ///< A 10 ms periodic timer, stopped after 1 s: 100
    std::uint32_t missedPeriods;     ///< Of that timer: 0
    std::int32_t pastDeadlineLateUs; ///< A timer due 1 ms into a call that stays busy 2 ms:
                                     ///< about 1000, not 71 minutes
    std::int32_t firstTimerDelayUs;  ///< With a 1 s timer running, a 2 ms one started from a
                                     ///< task: about 2000, not 1 s
};

/** @brief The scenarios of the check, each with its timers; each call is checked against the
 *         deadline that its start gave */
class Check
{
  public:
    /**
     * @brief Constructor; no timer runs yet
     * @param timers The manager of the timers
     * @param results Where the results go
     */
    Check(act::timer::AbsTimerManager &timers, volatile Results &results)
        : m_timers(timers),
          m_results(results),
          m_periodic(timers, [this](Timer::StartId /*start*/) { onPeriodic(); }),
          m_stopPeriodic(timers, [this](Timer::StartId /*start*/) { onStopPeriodic(); }),
          m_busy(timers, [this](Timer::StartId /*start*/) { onBusy(); }),
          m_pastDeadline(timers, [this](Timer::StartId /*start*/) { onPastDeadline(); }),
          m_first(timers, [this](Timer::StartId /*start*/) { onFirst(); }),
          m_end(timers, [this](Timer::StartId /*start*/) { onEnd(); })
    {
    }

    /**
     * @brief Start the scenarios that the thread of the passes runs alone
     * @note Once the counter runs.
     */
    void start()
    {
        const Clock::time_point now = m_timers.now();
        m_periodicStart = now;
        m_stopPeriodicDeadline = now + STOP_PERIODIC_AFTER;
        m_busyDeadline = now + BUSY_AFTER;
        m_pastDeadlineDeadline = now + PAST_DEADLINE_AFTER;
        m_periodic.startPeriodic(PERIOD);
        m_stopPeriodic.startOnce(STOP_PERIODIC_AFTER);
        m_busy.startOnce(BUSY_AFTER);
        // Started here, behind the busy one: its start never makes it the first one, and so
        // never wakes the thread of the passes.
        m_pastDeadline.startOnce(PAST_DEADLINE_AFTER);
    }

    /** @brief Start the timer whose call ends the check, from a task, once no other one runs */
    void startEnd()
    {
        m_endDeadline = m_timers.now() + END_AFTER;
        m_end.startOnce(END_AFTER);
    }

    /** @brief Start a timer from a task, while the one of the end runs: it becomes the first one */
    void startFirst()
    {
        m_firstStart = m_timers.now();
        m_first.startOnce(FIRST_DELAY);
    }

  private:
    /**
     * @brief Check a call against the deadline its start gave, and count it if it is early
     * @return How late it is; negative if early
     */
    Clock::duration lateness(Clock::time_point deadline)
    {
        const Clock::duration late = m_timers.now() - deadline;
        if (late < Clock::duration::zero())
        {
            m_results.earlyCalls = m_results.earlyCalls + 1U;
        }
        return late;
    }

    /**
     * @brief Check a call as lateness() does, and keep how late it is if it is the latest
     * @return How late it is; negative if early
     */
    Clock::duration checkOnTime(Clock::time_point deadline)
    {
        const Clock::duration late = lateness(deadline);
        const auto lateUs =
            static_cast<std::uint32_t>(std::max(late, Clock::duration::zero()).count());
        const std::uint32_t maxLateUs = m_results.maxLateUs;
        m_results.maxLateUs = std::max(maxLateUs, lateUs);
        return late;
    }

    void onPeriodic()
    {
        const std::uint32_t calls = m_results.periodicCalls + 1U;
        m_results.periodicCalls = calls;
        // Its deadlines do not drift: the nth is n periods after its start.
        static_cast<void>(checkOnTime(m_periodicStart + (PERIOD * calls)));
    }

    void onStopPeriodic()
    {
        static_cast<void>(checkOnTime(m_stopPeriodicDeadline));
        m_results.missedPeriods = m_periodic.missedPeriods();
        m_periodic.stop(); // a timer stopped from the call of another one
    }

    void onBusy()
    {
        static_cast<void>(checkOnTime(m_busyDeadline));
        // Busy past the deadline of the past deadline timer. The pass of this call does not call
        // it, its deadline being after the time of the pass; the thread finds it passed once the
        // pass ends, with no wake-up pending.
        const Clock::time_point busyStart = m_timers.now();
        while (m_timers.now() - busyStart < BUSY_TIME)
        {
        }
    }

    void onPastDeadline()
    {
        const Clock::duration late = lateness(m_pastDeadlineDeadline);
        m_results.pastDeadlineLateUs = static_cast<std::int32_t>(late.count());
    }

    void onFirst()
    {
        const Clock::duration late = checkOnTime(m_firstStart + FIRST_DELAY);
        m_results.firstTimerDelayUs = static_cast<std::int32_t>((FIRST_DELAY + late).count());
    }

    void onEnd()
    {
        static_cast<void>(checkOnTime(m_endDeadline));
        setDone();
    }

    /**
     * @brief Set done: where check.gdb stops, once every call is measured
     * @note Measures nothing: TIM5 counts on while the debugger holds the core, so a time read
     *       after the stop would be late by the length of the stop.
     */
    [[gnu::noinline]] void setDone()
    {
        m_results.done = 1U;
    }

    static constexpr Clock::duration PERIOD = 10ms;
    static constexpr Clock::duration STOP_PERIODIC_AFTER = 1005ms;
    static constexpr Clock::duration BUSY_AFTER = 1100ms;
    static constexpr Clock::duration BUSY_TIME = 2ms;
    // Due 1 ms into the busy call: passed by BUSY_TIME less 1 ms once it returns.
    static constexpr Clock::duration PAST_DEADLINE_AFTER = BUSY_AFTER + 1ms;
    static constexpr Clock::duration END_AFTER = 1s;
    static constexpr Clock::duration FIRST_DELAY = 2ms;

    act::timer::AbsTimerManager &m_timers;
    volatile Results &m_results;
    Clock::time_point m_periodicStart;
    Clock::time_point m_stopPeriodicDeadline;
    Clock::time_point m_busyDeadline;
    Clock::time_point m_pastDeadlineDeadline;
    Clock::time_point m_firstStart;
    Clock::time_point m_endDeadline;

    // The timers last: destroyed first, before what their calls use.
    Timer m_periodic;
    Timer m_stopPeriodic;
    Timer m_busy;
    Timer m_pastDeadline;
    Timer m_first;
    Timer m_end;
};

/** @brief The priority of the thread of the timers: the highest, as their calls only post */
constexpr UBaseType_t TIMERS_PRIORITY = configMAX_PRIORITIES - 1U;

/** @brief The size of the stack of the thread of the timers, in bytes */
constexpr std::size_t TIMERS_STACK_BYTES = 1024;

/** @brief The depth of the stack of each task of the check, in words */
constexpr std::size_t TASK_STACK_DEPTH = 256;

/** @brief When the task of the check starts its timers: once the scenarios of the passes end */
constexpr std::uint32_t STARTER_DELAY_MS = 1200U;

/** @brief How long the task of the check waits between its two starts: the thread then waits for
 *         the deadline of the first one */
constexpr std::uint32_t BETWEEN_STARTS_MS = 10U;

// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables): the objects of the program,
// static as on the board, and the results the debugger reads.
[[gnu::used]] volatile Results checkResults{};

Tim5Counter timeCounter;
Tim5TimerManager timers{timeCounter, Tim5Counter::Channel::CH3};
act::os::ThreadStack<TIMERS_STACK_BYTES> timersStack;
Check check{timers, checkResults};

std::array<StackType_t, TASK_STACK_DEPTH> samplerStack{};
StaticTask_t samplerTask{};
std::array<StackType_t, TASK_STACK_DEPTH> starterStack{};
StaticTask_t starterTask{};
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

/** @brief A low priority task that reads the time across the overflow of the counter */
void sampleNow(void * /*unused*/)
{
    constexpr std::uint64_t overflowAt = 1U; // the high 32 bits after the overflow
    constexpr unsigned int highShift = 32U;  // the shift of the high 32 bits
    Clock::time_point previous = timers.now();
    for (;;)
    {
        const Clock::time_point current = timers.now();
        checkResults.nowSamples = checkResults.nowSamples + 1U;
        if (current < previous)
        {
            checkResults.nowBackwardSteps = checkResults.nowBackwardSteps + 1U;
        }
        if ((static_cast<std::uint64_t>(current.time_since_epoch().count()) >> highShift) ==
            overflowAt)
        {
            checkResults.nowOverflowSeen = 1U;
        }
        previous = current;
    }
}

/** @brief A task that starts timers, apart from the thread of the passes */
void startFromTask(void * /*unused*/)
{
    vTaskDelay(pdMS_TO_TICKS(STARTER_DELAY_MS));
    check.startEnd();
    vTaskDelay(pdMS_TO_TICKS(BETWEEN_STARTS_MS));
    check.startFirst();
    for (;;)
    {
        vTaskDelay(portMAX_DELAY);
    }
}

} // namespace

int main()
{
    timers.start({.name = "timers", .priority = TIMERS_PRIORITY, .stack = timersStack});
    // The counter jumps to 65 ms before its overflow, so that the check crosses it.
    constexpr std::uint32_t beforeOverflow = 0xFFFF'0000U;
    // NOLINTNEXTLINE(*-pro-type-cstyle-cast,*-pro-type-reinterpret-cast,performance-no-int-to-ptr)
    TIM5->CNT = beforeOverflow;

    check.start();
    xTaskCreateStatic(&sampleNow,
                      "sampler",
                      TASK_STACK_DEPTH,
                      nullptr,
                      tskIDLE_PRIORITY + 1U,
                      samplerStack.data(),
                      &samplerTask);
    xTaskCreateStatic(&startFromTask,
                      "starter",
                      TASK_STACK_DEPTH,
                      nullptr,
                      tskIDLE_PRIORITY + 2U,
                      starterStack.data(),
                      &starterTask);
    vTaskStartScheduler();
    for (;;)
    {
    }
}
