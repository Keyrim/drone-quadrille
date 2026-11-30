// The check of the time on the Wi-Fi module: the driver of esp_timer under the time manager, on the
// real chip. The same scenarios as the check of the flight controller board, but the overflow:
// esp_timer counts on 64 bits.

#include "time_check.hpp"

#include "time/esp32c3/esp_timer_clock_driver.hpp"
#include "time/services/time_manager.hpp"
#include "time/services/timeout.hpp"
#include "time/services/timer.hpp"
#include "time/types/clocks.hpp"

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <array>
#include <atomic>
#include <cinttypes>
#include <cstddef>
#include <cstdint>
#include <cstdio>

namespace quadrille::time
{
namespace
{

    using std::chrono_literals::operator""ms;

    /** @brief What the check measures; every time in microseconds */
    struct Results
    {
        std::atomic<bool> done{false};          ///< true once every result is in
        std::atomic<std::uint32_t> nowSamples;  ///< Reads of now() during the check
        std::atomic<std::uint32_t> nowBackward; ///< Reads that went back: must be 0
        std::int64_t timeoutDelay{};            ///< Measured delay of a 100 ms countdown
        std::uint32_t periodicCalls{};          ///< Calls of a 10 ms timer, stopped after 1 s
        std::uint32_t restartsInCall{};    ///< Calls of a countdown that restarts itself 5 times
        std::uint32_t selfStoppedCalls{};  ///< Calls of a timer that stops itself at its 3rd call
        std::uint32_t slowCalls{};         ///< Calls of a 5 ms timer whose 2nd call takes 12 ms
        std::uint32_t slowMissedPeriods{}; ///< Its missed periods: 1, the deadline of 20 ms
    };

    /** @brief The scenarios of the check, each with its countdowns and timers */
    class Check
    {
      public:
        Check(TimeManager &time, Results &results)
            : m_time(time),
              m_results(results),
              m_delayTimeout(time.createTimeout<LogicalClock, &Check::onDelayTimeout>(*this)),
              m_periodic(time.createTimer<SystemClock, &Check::onPeriodic>(*this)),
              m_stopPeriodic(time.createTimeout<LogicalClock, &Check::onStopPeriodic>(*this)),
              m_restarting(time.createTimeout<SystemClock, &Check::onRestarting>(*this)),
              m_selfStopping(time.createTimer<LogicalClock, &Check::onSelfStopping>(*this)),
              m_slow(time.createTimer<SystemClock, &Check::onSlow>(*this)),
              m_end(time.createTimeout<LogicalClock, &Check::onEnd>(*this))
        {
        }

        void start()
        {
            // Measured on the system clock: the logical time is never compared by hand (CPP-22).
            m_delayStart = m_time.now<SystemClock>().time_since_epoch();
            m_delayTimeout.start(100ms);
            m_periodic.start(10ms);
            m_stopPeriodic.start(1005ms);
            m_restarting.start(20ms);
            m_selfStopping.start(30ms);
            m_slow.start(5ms);
            m_end.start(1500ms);
        }

      private:
        void onDelayTimeout()
        {
            const Duration delay = m_time.now<SystemClock>().time_since_epoch() - m_delayStart;
            m_results.timeoutDelay = delay.count();
        }

        void onPeriodic()
        {
            ++m_results.periodicCalls;
        }

        void onStopPeriodic()
        {
            m_periodic.stop(); // a timer stopped from the call of another clock
        }

        void onRestarting()
        {
            ++m_results.restartsInCall;
            if (m_results.restartsInCall < RESTARTS)
            {
                m_restarting.start(20ms);
            }
        }

        void onSelfStopping()
        {
            ++m_results.selfStoppedCalls;
            if (m_results.selfStoppedCalls == SELF_STOP_AT)
            {
                m_selfStopping.stop();
            }
        }

        void onSlow()
        {
            ++m_results.slowCalls;
            if (m_results.slowCalls == 2U)
            {
                const Duration start = m_time.now<SystemClock>().time_since_epoch();
                while (m_time.now<SystemClock>().time_since_epoch() - start < Duration{12ms})
                {
                }
            }
            if (m_results.slowCalls == SLOW_STOP_AT)
            {
                m_results.slowMissedPeriods = m_slow.missedPeriods();
                m_slow.stop();
            }
        }

        void onEnd()
        {
            m_results.done = true;
        }

        static constexpr std::uint32_t RESTARTS = 5U;
        static constexpr std::uint32_t SELF_STOP_AT = 3U;
        static constexpr std::uint32_t SLOW_STOP_AT = 5U;

        TimeManager &m_time;
        Results &m_results;
        Duration m_delayStart{};
        Timeout m_delayTimeout;
        Timer m_periodic;
        Timeout m_stopPeriodic;
        Timeout m_restarting;
        Timer m_selfStopping;
        Timer m_slow;
        Timeout m_end;
    };

    /** @brief The context of the task that reads the time during the check */
    struct Sampler
    {
        TimeManager &time;
        Results &results;
    };

    /** @brief A low priority task that reads the time until the end of the check */
    void sampleNow(void *context)
    {
        auto &sampler = *static_cast<Sampler *>(context);
        Duration previous = sampler.time.now<SystemClock>().time_since_epoch();
        while (!sampler.results.done)
        {
            const Duration current = sampler.time.now<SystemClock>().time_since_epoch();
            ++sampler.results.nowSamples;
            if (current < previous)
            {
                ++sampler.results.nowBackward;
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

    constexpr std::size_t SAMPLER_STACK_DEPTH = 2048;

    // NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables): static, as on the board
    EspTimerClockDriver systemDriver;
    EspTimerClockDriver logicalDriver;
    TimeManager timeManager{systemDriver, logicalDriver};
    Results results;
    Check check{timeManager, results};
    Sampler sampler{timeManager, results};
    std::array<StackType_t, SAMPLER_STACK_DEPTH> samplerStack{};
    StaticTask_t samplerTask{};
    // NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

} // namespace

bool runBoardCheck()
{
    if (!timeManager.init())
    {
        std::printf("time: init FAILED\n");
        return false;
    }
    check.start();
    xTaskCreateStatic(&sampleNow,
                      "sampler",
                      SAMPLER_STACK_DEPTH,
                      &sampler,
                      tskIDLE_PRIORITY + 1U,
                      samplerStack.data(),
                      &samplerTask);
    while (!results.done)
    {
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    constexpr std::int64_t delayMax = 101'000; // 1 ms of margin on a 100 ms countdown
    bool passed = true;
    passed &= expectAtLeast("nowSamples", results.nowSamples, 1);
    passed &= expect("nowBackward", results.nowBackward, 0, 0);
    passed &= expect("timeoutDelay", results.timeoutDelay, 100'000, delayMax);
    passed &= expect("periodicCalls", results.periodicCalls, 100, 100);
    passed &= expect("restartsInCall", results.restartsInCall, 5, 5);
    passed &= expect("selfStoppedCalls", results.selfStoppedCalls, 3, 3);
    passed &= expect("slowCalls", results.slowCalls, 5, 5);
    passed &= expect("slowMissedPeriods", results.slowMissedPeriods, 1, 1);
    return passed;
}

} // namespace quadrille::time
