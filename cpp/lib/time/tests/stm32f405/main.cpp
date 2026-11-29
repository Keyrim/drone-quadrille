// The check of the time on the flight controller board: the driver of TIM5 and FreeRTOS under the
// time manager, on the real chip. Its results are in `checkResults`, read with a debugger once
// `done` is set: check.gdb, next to this file, flashes the board, runs it and prints them.

#include "time/services/time_manager.hpp"
#include "time/services/timeout.hpp"
#include "time/services/timer.hpp"
#include "time/stm32f405/freertos_clock_driver.hpp"
#include "time/stm32f405/tim5_counter.hpp"
#include "time/types/clocks.hpp"

#include <FreeRTOS.h>
#include <stm32f4xx.h>
#include <task.h>

#include <array>
#include <cstddef>
#include <cstdint>

namespace
{

using quadrille::time::Duration;
using quadrille::time::LogicalClock;
using quadrille::time::SystemClock;
using quadrille::time::TimeManager;
using quadrille::time::Timeout;
using quadrille::time::Timer;
using std::chrono_literals::operator""ms;

/** @brief What the check measures; every time in microseconds */
struct Results
{
    std::uint32_t done;             ///< 1 once every result is in
    std::uint32_t nowSamples;       ///< Reads of now() across the overflow of the counter
    std::uint32_t nowBackwardSteps; ///< Reads that went back: must be 0
    std::uint32_t nowOverflowSeen;  ///< 1 if the reads crossed the overflow
    std::int32_t timeoutDelay;      ///< Measured delay of a 100 ms countdown
    std::uint32_t periodicCalls;    ///< Calls of a 10 ms timer, stopped after 1 s by a countdown
    std::uint32_t restartsInCall;   ///< Calls of a countdown that restarts itself 5 times
    std::uint32_t selfStoppedCalls; ///< Calls of a timer that stops itself at its 3rd call
    std::uint32_t slowCalls;        ///< Calls of a 5 ms timer whose 2nd call, at 10 ms, takes 12 ms
    std::uint32_t slowMissedPeriods; ///< Its missed periods: 1, the deadline of 20 ms
};

// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables): the objects of the program,
// static as on the board, and the results the debugger reads.
[[gnu::used]] volatile Results checkResults{};

quadrille::time::Tim5Counter timeCounter;
quadrille::time::FreeRtosClockDriver systemDriver{timeCounter,
                                                  quadrille::time::Tim5Counter::Channel::CH1};
quadrille::time::FreeRtosClockDriver logicalDriver{timeCounter,
                                                   quadrille::time::Tim5Counter::Channel::CH2};
TimeManager timeManager{systemDriver, logicalDriver};
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

/** @brief The scenarios of the check, each with its countdowns and timers */
class Check
{
  public:
    explicit Check(TimeManager &time)
        : m_time(time),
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
        m_results.timeoutDelay = static_cast<std::int32_t>(delay.count());
    }

    void onPeriodic()
    {
        m_results.periodicCalls = m_results.periodicCalls + 1U;
    }

    void onStopPeriodic()
    {
        m_periodic.stop(); // a timer stopped from the call of another clock
    }

    void onRestarting()
    {
        m_results.restartsInCall = m_results.restartsInCall + 1U;
        if (m_results.restartsInCall < RESTARTS)
        {
            m_restarting.start(20ms);
        }
    }

    void onSelfStopping()
    {
        m_results.selfStoppedCalls = m_results.selfStoppedCalls + 1U;
        if (m_results.selfStoppedCalls == SELF_STOP_AT)
        {
            m_selfStopping.stop();
        }
    }

    void onSlow()
    {
        m_results.slowCalls = m_results.slowCalls + 1U;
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
        m_results.done = 1U;
    }

    static constexpr std::uint32_t RESTARTS = 5U;
    static constexpr std::uint32_t SELF_STOP_AT = 3U;
    static constexpr std::uint32_t SLOW_STOP_AT = 5U;

    TimeManager &m_time;
    volatile Results &m_results{checkResults};
    Duration m_delayStart{};
    Timeout m_delayTimeout;
    Timer m_periodic;
    Timeout m_stopPeriodic;
    Timeout m_restarting;
    Timer m_selfStopping;
    Timer m_slow;
    Timeout m_end;
};

// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables): static, as on the board
Check check{timeManager};

/** @brief A low priority task that reads the time across the overflow of the counter */
void sampleNow(void * /*unused*/)
{
    constexpr std::uint32_t overflowAt = 1U; // the high 32 bits after the overflow
    constexpr unsigned int highShift = 32U;  // the shift of the high 32 bits
    Duration previous = timeManager.now<SystemClock>().time_since_epoch();
    for (;;)
    {
        const Duration current = timeManager.now<SystemClock>().time_since_epoch();
        checkResults.nowSamples = checkResults.nowSamples + 1U;
        if (current < previous)
        {
            checkResults.nowBackwardSteps = checkResults.nowBackwardSteps + 1U;
        }
        if ((static_cast<std::uint64_t>(current.count()) >> highShift) == overflowAt)
        {
            checkResults.nowOverflowSeen = 1U;
        }
        previous = current;
    }
}

constexpr std::size_t SAMPLER_STACK_DEPTH = 256;
// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables): the memory of the task
std::array<StackType_t, SAMPLER_STACK_DEPTH> samplerStack{};
StaticTask_t samplerTask{};
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

} // namespace

int main()
{
    if (!timeManager.init())
    {
        for (;;)
        {
        }
    }
    // The counter jumps to 65 ms before its overflow, so that the check crosses it.
    constexpr std::uint32_t beforeOverflow = 0xFFFF'0000U;
    // NOLINTNEXTLINE(*-pro-type-cstyle-cast,*-pro-type-reinterpret-cast,performance-no-int-to-ptr)
    TIM5->CNT = beforeOverflow;

    check.start();
    xTaskCreateStatic(&sampleNow,
                      "sampler",
                      SAMPLER_STACK_DEPTH,
                      nullptr,
                      tskIDLE_PRIORITY + 1U,
                      samplerStack.data(),
                      &samplerTask);
    vTaskStartScheduler();
    for (;;)
    {
    }
}
