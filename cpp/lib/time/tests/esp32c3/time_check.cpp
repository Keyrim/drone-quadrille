// The check of the timers on the Wi-Fi module: the timer manager it is given, on the real chip.
// The same scenarios as the check of the flight controller board, one after the other, but the
// overflow: the time of the module counts on 64 bits.
// - from the start, a 10 ms periodic timer, stopped at 1005 ms by the call of another timer;
// - at 1100 ms, a call that stays busy 2 ms, while a timer started with the others falls due 1 ms
//   into it: its deadline has passed when the thread of the passes is done with the call, and
//   no wake-up is pending then;
// - at 1200 ms, the calling task starts a 1 s timer, then, 10 ms later, a 2 ms one: a start that
//   makes its timer the first one, while the thread waits for a later deadline. The 1 s call ends
//   the check.

#include "time_check.hpp"

#include <act_os/clock.hpp>
#include <act_timer/abs_timer_manager.hpp>
#include <act_timer/timer.hpp>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cinttypes>
#include <cstddef>
#include <cstdint>
#include <cstdio>

namespace quadrille::time
{
namespace
{

    using act::os::Clock;
    using act::timer::Timer;
    using std::chrono_literals::operator""ms;
    using std::chrono_literals::operator""s;

    /** @brief What the check measures; every time in microseconds */
    struct Results
    {
        std::atomic<bool> done{false};               ///< true once every result is in
        std::atomic<std::uint32_t> nowSamples;       ///< Reads of now() during the check
        std::atomic<std::uint32_t> nowBackwardSteps; ///< Reads that went back: must be 0
        std::uint32_t earlyCalls{};        ///< Calls before their deadline, every timer: must be 0
        std::uint32_t maxLateUs{};         ///< The latest call, but the past deadline: under 2000
        std::uint32_t periodicCalls{};     ///< A 10 ms periodic timer, stopped after 1 s: 100
        std::uint32_t missedPeriods{};     ///< Of that timer: 0
        std::int64_t pastDeadlineLateUs{}; ///< A timer due 1 ms into a call that stays busy
                                           ///< 2 ms: about 1000
        std::int64_t firstTimerDelayUs{};  ///< With a 1 s timer running, a 2 ms one started from
                                           ///< a task: about 2000, not 1 s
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
        Check(act::timer::AbsTimerManager &timers, Results &results)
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

        /** @brief Start the scenarios that the thread of the passes runs alone */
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

        /** @brief Start the timer whose call ends the check, from a task, once no other runs */
        void startEnd()
        {
            m_endDeadline = m_timers.now() + END_AFTER;
            m_end.startOnce(END_AFTER);
        }

        /** @brief Start a timer from a task, while the one of the end runs: it becomes the first */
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
                ++m_results.earlyCalls;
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
            m_results.maxLateUs = std::max(m_results.maxLateUs, lateUs);
            return late;
        }

        void onPeriodic()
        {
            ++m_results.periodicCalls;
            // Its deadlines do not drift: the nth is n periods after its start.
            static_cast<void>(checkOnTime(m_periodicStart + (PERIOD * m_results.periodicCalls)));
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
            // Busy past the deadline of the past deadline timer. The pass of this call does not
            // call it, its deadline being after the time of the pass; the thread finds it passed
            // once the pass ends, with no wake-up pending.
            const Clock::time_point busyStart = m_timers.now();
            while (m_timers.now() - busyStart < BUSY_TIME)
            {
            }
        }

        void onPastDeadline()
        {
            m_results.pastDeadlineLateUs = lateness(m_pastDeadlineDeadline).count();
        }

        void onFirst()
        {
            const Clock::duration late = checkOnTime(m_firstStart + FIRST_DELAY);
            m_results.firstTimerDelayUs = (FIRST_DELAY + late).count();
        }

        void onEnd()
        {
            static_cast<void>(checkOnTime(m_endDeadline));
            m_results.done = true;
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
        Results &m_results;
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

    /** @brief The depth of the stack of the task that reads the time, in bytes */
    constexpr std::size_t SAMPLER_STACK_DEPTH = 2048;

    /** @brief When the calling task starts its timers: once the scenarios of the passes end */
    constexpr std::uint32_t STARTER_DELAY_MS = 1200U;

    /** @brief How long the calling task waits between its two starts: the thread then waits for
     *         the deadline of the first one */
    constexpr std::uint32_t BETWEEN_STARTS_MS = 10U;

    /** @brief How late a call may be: a tick of 1 ms, plus the scheduling */
    constexpr std::int64_t LATE_MAX_US = 2000;

    // NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables): static, as on the board
    Results results;
    std::array<StackType_t, SAMPLER_STACK_DEPTH> samplerStack{};
    StaticTask_t samplerTask{};
    // NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

    /** @brief A low priority task that reads the time of the manager until the end of the check */
    void sampleNow(void *context)
    {
        auto &timers = *static_cast<act::timer::AbsTimerManager *>(context);
        Clock::time_point previous = timers.now();
        while (!results.done)
        {
            const Clock::time_point current = timers.now();
            ++results.nowSamples;
            if (current < previous)
            {
                ++results.nowBackwardSteps;
            }
            previous = current;
            taskYIELD();
        }
        vTaskSuspend(nullptr);
    }

    /** @brief Print one result next to the values expected, from low to high */
    bool expect(const char *name, std::int64_t value, std::int64_t low, std::int64_t high)
    {
        const bool passed = value >= low && value <= high;
        std::printf("time: %-18s %10" PRId64 "  expected %" PRId64 "..%" PRId64 "  %s\n",
                    name,
                    value,
                    low,
                    high,
                    passed ? "ok" : "FAILED");
        return passed;
    }

    /** @brief Print one result next to the lowest value expected */
    bool expectAtLeast(const char *name, std::int64_t value, std::int64_t low)
    {
        const bool passed = value >= low;
        std::printf("time: %-18s %10" PRId64 "  expected >= %" PRId64 "  %s\n",
                    name,
                    value,
                    low,
                    passed ? "ok" : "FAILED");
        return passed;
    }

} // namespace

bool runBoardCheck(act::timer::AbsTimerManager &timers)
{
    // Static, as on the board: made at the first call, with the manager it is given.
    static Check check{timers, results};

    xTaskCreateStatic(&sampleNow,
                      "sampler",
                      SAMPLER_STACK_DEPTH,
                      &timers,
                      tskIDLE_PRIORITY + 1U,
                      samplerStack.data(),
                      &samplerTask);
    check.start();
    vTaskDelay(pdMS_TO_TICKS(STARTER_DELAY_MS));
    check.startEnd();
    vTaskDelay(pdMS_TO_TICKS(BETWEEN_STARTS_MS));
    check.startFirst();
    while (!results.done)
    {
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    constexpr std::int64_t pastDeadlineLate = 1000; // the busy time, less 1 ms
    constexpr std::int64_t firstDelay = 2000;       // the delay of the timer
    bool passed = true;
    passed &= expectAtLeast("nowSamples", results.nowSamples, 1);
    passed &= expect("nowBackwardSteps", results.nowBackwardSteps, 0, 0);
    passed &= expect("earlyCalls", results.earlyCalls, 0, 0);
    passed &= expect("maxLateUs", results.maxLateUs, 0, LATE_MAX_US - 1);
    passed &= expect("periodicCalls", results.periodicCalls, 100, 100);
    passed &= expect("missedPeriods", results.missedPeriods, 0, 0);
    passed &= expect("pastDeadlineLateUs",
                     results.pastDeadlineLateUs,
                     pastDeadlineLate,
                     pastDeadlineLate + LATE_MAX_US);
    passed &= expect("firstTimerDelayUs",
                     results.firstTimerDelayUs,
                     firstDelay,
                     firstDelay + LATE_MAX_US);
    return passed;
}

} // namespace quadrille::time
