// The test program of the flight controller board: runs its checks in a task, one after the
// other, and logs each result through RTT, read by `scripts/logs.sh stm32f405`. The speed test,
// over the UART link, runs on the path of speed_test_settings.hpp, and waits for ever for the other
// end: on UART, the Wi-Fi module, wired and running its board check; on CHAIN, the ground, behind
// the module that relays. On WIFI, the board is not on the path, and passes. Last, the call of a
// timer reads the least stack the thread of the timers has left free.

#include "uart_speed_check.hpp"

#include "diag/services/diag_manager.hpp"
#include "diag/stm32f405/rtt_log_sink.hpp"
#include "time/services/time_manager.hpp"
#include "time/stm32f405/tim5_counter.hpp"
#include "time/stm32f405/tim5_timer_manager.hpp"
#include "time/types/clocks.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <portmacro.h>
#include <projdefs.h>
#include <task.h>

#include <act_os/clock.hpp>
#include <act_os/notification.hpp>
#include <act_os/thread.hpp>
#include <act_timer/timer.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>

namespace
{

/** @brief The depth of the stack of the task of the checks, in words: 4 KB, for the speed test,
 *         which encodes a record and a frame on it; the test logs what is left */
constexpr std::size_t CHECK_STACK_DEPTH = 1024;

/** @brief The priority of the task of the checks: below the object of datalink, so that a check
 *         never starves the link */
constexpr UBaseType_t CHECK_PRIORITY = configMAX_PRIORITIES - 4U;

/** @brief The priority of the thread of the timers: the highest, as their calls only post */
constexpr UBaseType_t TIMERS_PRIORITY = configMAX_PRIORITIES - 1U;

/** @brief The size of the stack of the thread of the timers, in bytes */
constexpr std::size_t TIMERS_STACK_BYTES = 1024;

/** @brief The longest wait for the call of a timer that reads the stack of the thread of the
 *         timers */
constexpr act::os::Clock::duration TIMERS_CALL_WAIT = std::chrono::seconds{1};

/** @brief The pause after each line logged, in milliseconds: RTT drops a line it cannot hold */
constexpr std::uint32_t LINE_PAUSE_MS = 10;

// The program lives as long as the board runs: its objects are static, made before the
// scheduler starts.
// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
quadrille::time::Tim5Counter timeCounter;
quadrille::time::TimeManager timeManager;
quadrille::time::Tim5TimerManager timers{timeCounter, quadrille::time::Tim5Counter::Channel::CH3};
act::os::ThreadStack<TIMERS_STACK_BYTES> timersStack;
/** @brief The one manager of the board, given for both clocks */
const quadrille::time::Clocks clocks{.system = timers, .logical = timers};
quadrille::diag::RttLogSink logSink;
quadrille::diag::DiagManager diagManager{clocks, logSink};
std::array<StackType_t, CHECK_STACK_DEPTH> checkStack{};
StaticTask_t checkTaskBuffer{};
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

/** @brief What the call of a timer reads in the thread of the timers */
struct TimersStackRead
{
    act::os::Notification called;            ///< Notified once the stack is read
    std::atomic<std::uint32_t> leftWords{0}; ///< The least stack the thread left free, in words
};

/**
 * @brief Log the least stack the thread of the timers has left free, in words, read in that
 *        thread by the call of a timer, then pause LINE_PAUSE_MS
 * @return true if the call came within TIMERS_CALL_WAIT
 */
bool logTimersStackLeft()
{
    // Before the timer, which is destroyed first and waits for its call in progress.
    TimersStackRead read;
    act::timer::Timer timer{timers, [&read](act::timer::Timer::StartId /*start*/) {
                                read.leftWords = static_cast<std::uint32_t>(
                                    uxTaskGetStackHighWaterMark(nullptr));
                                read.called.notify();
                            }};
    timer.startOnce(act::timer::Timer::MIN_DELAY);
    const bool called = read.called.waitUntil(act::os::Clock::now() + TIMERS_CALL_WAIT);
    if (called)
    {
        diagManager.rootLogger().info()
            << "board check: timersStackLeftWords " << read.leftWords.load();
    }
    else
    {
        diagManager.rootLogger().error() << "board check: the call of a timer did not come";
    }
    vTaskDelay(pdMS_TO_TICKS(LINE_PAUSE_MS));
    return called;
}

/** @brief The task of the checks: runs each, whatever the result of the one before, logs the
 *         verdict, then blocks for ever, while the link of the speed test keeps running */
void checkTask(void * /*unused*/)
{
    const bool speedPassed =
        quadrille::datalink::runUartSpeedTest(clocks, timeManager, diagManager);
    // Once the checks ran: what they took of the stack of the timers is in the figure.
    const bool timersRead = logTimersStackLeft();
    diagManager.rootLogger().info()
        << "board check: " << (speedPassed && timersRead ? "PASSED" : "FAILED");
    for (;;)
    {
        vTaskDelay(portMAX_DELAY);
    }
}

} // namespace

int main()
{
    // The managers in the order of their dependencies, each used once its init() succeeded
    // (CPP-21). The timers before the scheduler: their calls come once it runs.
    if (!timeManager.init() || !diagManager.init())
    {
        for (;;)
        {
        }
    }
    timers.start({.name = "timers", .priority = TIMERS_PRIORITY, .stack = timersStack});
    diagManager.rootLogger().info() << "board check: start";
    xTaskCreateStatic(&checkTask,
                      "check",
                      CHECK_STACK_DEPTH,
                      nullptr,
                      CHECK_PRIORITY,
                      checkStack.data(),
                      &checkTaskBuffer);
    vTaskStartScheduler();
    // Reached only when FreeRTOS cannot start.
    for (;;)
    {
    }
}
