// The test program of the flight controller board: runs its checks in a task, one after the
// other, and logs each result through RTT, read by `scripts/logs.sh stm32f405`. The speed test,
// over the UART link, runs on the path of speed_test_settings.hpp, and waits for ever for the other
// end: on UART, the Wi-Fi module, wired and running its board check; on CHAIN, the ground, behind
// the module that relays. On WIFI, the board is not on the path, and passes.

#include "uart_speed_check.hpp"

#include "diag/services/diag_manager.hpp"
#include "diag/stm32f405/rtt_log_sink.hpp"
#include "time/services/time_manager.hpp"
#include "time/stm32f405/freertos_clock_driver.hpp"
#include "time/stm32f405/tim5_counter.hpp"
#include "time/stm32f405/tim5_timer_manager.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <portmacro.h>
#include <task.h>

#include <act_os/thread.hpp>

#include <array>
#include <cstddef>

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

// The program lives as long as the board runs: its objects are static, made before the
// scheduler starts.
// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
quadrille::time::Tim5Counter timeCounter;
quadrille::time::FreeRtosClockDriver systemClockDriver{timeCounter,
                                                       quadrille::time::Tim5Counter::Channel::CH1};
quadrille::time::FreeRtosClockDriver logicalClockDriver{timeCounter,
                                                        quadrille::time::Tim5Counter::Channel::CH2};
quadrille::time::TimeManager timeManager{systemClockDriver, logicalClockDriver};
quadrille::time::Tim5TimerManager timers{timeCounter, quadrille::time::Tim5Counter::Channel::CH3};
act::os::ThreadStack<TIMERS_STACK_BYTES> timersStack;
quadrille::diag::RttLogSink logSink;
quadrille::diag::DiagManager diagManager{timeManager, logSink};
std::array<StackType_t, CHECK_STACK_DEPTH> checkStack{};
StaticTask_t checkTaskBuffer{};
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

/** @brief The task of the checks: runs each, whatever the result of the one before, logs the
 *         verdict, then blocks for ever, while the link of the speed test keeps running */
void checkTask(void * /*unused*/)
{
    const bool speedPassed =
        quadrille::datalink::runUartSpeedTest({.system = timers, .logical = timers},
                                              timeManager,
                                              diagManager);
    diagManager.rootLogger().info() << "board check: " << (speedPassed ? "PASSED" : "FAILED");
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
