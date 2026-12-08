// The check of datalink on the flight controller board: three managers, drone - gateway - ground,
// over links in memory, each in its own FreeRtosDatalinkDriver, under the time and the diag of the
// board (board_scenario.hpp). The results are in `checkResults`, read with a debugger once the
// scenario is over: check.gdb, next to this file, flashes the board, runs it and prints them.

#include "board_scenario.hpp"

#include "datalink/stm32f405/freertos_datalink_driver.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/stm32f405/rtt_log_sink.hpp"
#include "time/services/time_manager.hpp"
#include "time/stm32f405/freertos_clock_driver.hpp"
#include "time/stm32f405/tim5_counter.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <portmacro.h>
#include <projdefs.h>
#include <task.h>

#include <array>
#include <cstddef>
#include <cstdint>

namespace
{

using quadrille::datalink::BoardScenario;
using quadrille::datalink::BoardScenarioResults;
using quadrille::datalink::FreeRtosDatalinkDriver;

/** @brief What the check reads: the results of the scenario, and the stack of the other tasks */
struct CheckResults
{
    /** @brief What the scenario measured; scenario.droneStackFree in words */
    BoardScenarioResults scenario;
    std::uint32_t gatewayStackLeftWords;  ///< Least stack the task of the gateway left free
    std::uint32_t groundStackLeftWords;   ///< Least stack the task of the ground left free
    std::uint32_t scenarioStackLeftWords; ///< Least stack the task of the scenario left free
    std::uint32_t ended;                  ///< 1 once every result is in, set where check.gdb stops
};

/** @brief The depth of the stack of the task of the scenario, in words: the 1.6 KB it uses on the
 *         Wi-Fi module, with a quarter left */
constexpr std::size_t SCENARIO_STACK_DEPTH = 768;

// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables): the objects of the program,
// static as on the board, and the results the debugger reads.
[[gnu::used]] volatile CheckResults checkResults{};

quadrille::time::Tim5Counter timeCounter;
quadrille::time::FreeRtosClockDriver systemDriver{timeCounter,
                                                  quadrille::time::Tim5Counter::Channel::CH1};
quadrille::time::FreeRtosClockDriver logicalDriver{timeCounter,
                                                   quadrille::time::Tim5Counter::Channel::CH2};
quadrille::time::TimeManager timeManager{systemDriver, logicalDriver};
quadrille::diag::RttLogSink logSink;
quadrille::diag::DiagManager diagManager{timeManager, logSink};
FreeRtosDatalinkDriver droneDriver;
FreeRtosDatalinkDriver gatewayDriver;
FreeRtosDatalinkDriver groundDriver;
BoardScenario scenario{timeManager, diagManager, droneDriver, gatewayDriver, groundDriver};
std::array<StackType_t, SCENARIO_STACK_DEPTH> scenarioStack{};
StaticTask_t scenarioTaskBuffer{};
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

/** @brief Waits in the task of the scenario */
void sleepMs(std::uint32_t milliseconds)
{
    vTaskDelay(pdMS_TO_TICKS(milliseconds));
}

/** @brief Where check.gdb stops: the scenario is over and every result is in */
[[gnu::noinline]] void onEnd()
{
    checkResults.ended = 1U;
}

/** @brief The task of the scenario */
void scenarioTask(void * /*unused*/)
{
    scenario.run(&sleepMs, checkResults.scenario);
    checkResults.scenario.droneStackFree = droneDriver.minimumFreeStackWords();
    checkResults.gatewayStackLeftWords = gatewayDriver.minimumFreeStackWords();
    checkResults.groundStackLeftWords = groundDriver.minimumFreeStackWords();
    checkResults.scenarioStackLeftWords =
        static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(nullptr));
    onEnd();
    for (;;)
    {
        vTaskDelay(portMAX_DELAY);
    }
}

// The priority of the clocks: the scenario starts the managers before a task of datalink, which
// has a lower one, runs.
constexpr UBaseType_t SCENARIO_PRIORITY = configMAX_PRIORITIES - 1U;

} // namespace

int main()
{
    if (!timeManager.init() || !diagManager.init())
    {
        for (;;)
        {
        }
    }
    xTaskCreateStatic(&scenarioTask,
                      "scenario",
                      SCENARIO_STACK_DEPTH,
                      nullptr,
                      SCENARIO_PRIORITY,
                      scenarioStack.data(),
                      &scenarioTaskBuffer);
    vTaskStartScheduler();
    for (;;)
    {
    }
}
