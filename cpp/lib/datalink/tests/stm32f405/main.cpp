// The check of datalink on the flight controller board: three managers, drone - gateway - ground,
// over links in memory, each in its own active object, under the timers, the time and the diag of
// the board (board_scenario.hpp). The results are in `checkResults`, read with a debugger once the
// scenario is over: check.gdb, next to this file, flashes the board, runs it and prints them.

#include "board_scenario.hpp"
#include "stack_probe.hpp"

#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/stm32f405/rtt_log_sink.hpp"
#include "time/services/time_manager.hpp"
#include "time/stm32f405/freertos_clock_driver.hpp"
#include "time/stm32f405/tim5_counter.hpp"
#include "time/stm32f405/tim5_timer_manager.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <portmacro.h>
#include <projdefs.h>
#include <task.h>

#include <act_ao/active_object.hpp>
#include <act_os/thread.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace
{

using quadrille::datalink::BoardScenario;
using quadrille::datalink::BoardScenarioResults;
using quadrille::datalink::DatalinkManager;
using quadrille::datalink::DatalinkWakeUp;
using quadrille::datalink::StackProbe;

/** @brief What the check reads: the results of the scenario, and the stack of the other tasks */
struct CheckResults
{
    /** @brief What the scenario measured; scenario.droneStackFree in words */
    BoardScenarioResults scenario;
    std::uint32_t gatewayStackLeftWords;  ///< Least stack the object of the gateway left free
    std::uint32_t groundStackLeftWords;   ///< Least stack the object of the ground left free
    std::uint32_t scenarioStackLeftWords; ///< Least stack the task of the scenario left free
    std::uint32_t ended;                  ///< 1 once every result is in, set where check.gdb stops
};

/** @brief The depth of the stack of the task of the scenario, in words: the 1.6 KB it uses on the
 *         Wi-Fi module, with a quarter left */
constexpr std::size_t SCENARIO_STACK_DEPTH = 768;

/** @brief The priority of the thread of the timers: the highest, as their calls only post */
constexpr UBaseType_t TIMERS_PRIORITY = configMAX_PRIORITIES - 1U;

/** @brief The size of the stack of the thread of the timers, in bytes */
constexpr std::size_t TIMERS_STACK_BYTES = 1024;

/** @brief The priority of the object of each node, as in the program of the board */
constexpr UBaseType_t DATALINK_PRIORITY = configMAX_PRIORITIES - 3U;

/** @brief The size of the stack of the object of each node, in bytes, as in the program of the
 *         board: 1024 words */
constexpr std::size_t DATALINK_STACK_BYTES = 4096;

/** @brief The stack the calling task left free at the least, in words */
std::uint32_t freeStackWords()
{
    return static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(nullptr));
}

/** @brief The thread of a node of the scenario, and the probe of its stack */
struct NodeThread
{
    act::ao::ActiveObject<DatalinkWakeUp, DatalinkManager::QUEUE_CAPACITY> object;
    act::os::ThreadStack<DATALINK_STACK_BYTES> stack{};
    std::optional<StackProbe> probe; ///< Made by start()

    /** @brief Link the probe in the manager, started, then start the object */
    void start(DatalinkManager &manager, const char *name)
    {
        probe.emplace(manager, &freeStackWords);
        object.start(manager, {.name = name, .priority = DATALINK_PRIORITY, .stack = stack});
    }

    /** @return The least stack the object left free, in words; 0 when it did not start */
    [[nodiscard]] std::uint32_t leastFree() const
    {
        return probe.has_value() ? probe->leastFree() : 0U;
    }
};

// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables): the objects of the program,
// static as on the board, and the results the debugger reads.
[[gnu::used]] volatile CheckResults checkResults{};

quadrille::time::Tim5Counter timeCounter;
quadrille::time::FreeRtosClockDriver systemDriver{timeCounter,
                                                  quadrille::time::Tim5Counter::Channel::CH1};
quadrille::time::FreeRtosClockDriver logicalDriver{timeCounter,
                                                   quadrille::time::Tim5Counter::Channel::CH2};
quadrille::time::TimeManager timeManager{systemDriver, logicalDriver};
quadrille::time::Tim5TimerManager timers{timeCounter, quadrille::time::Tim5Counter::Channel::CH3};
act::os::ThreadStack<TIMERS_STACK_BYTES> timersStack;
quadrille::diag::RttLogSink logSink;
quadrille::diag::DiagManager diagManager{timeManager, logSink};
// Before the scenario, whose managers post to them.
NodeThread drone;
NodeThread gateway;
NodeThread ground;
BoardScenario scenario{{.system = timers, .logical = timers},
                       timeManager,
                       diagManager,
                       drone.object,
                       gateway.object,
                       ground.object};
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

/** @brief The task of the scenario: starts the managers, then their objects, then runs it */
void scenarioTask(void * /*unused*/)
{
    if (scenario.start())
    {
        drone.start(scenario.drone(), "drone");
        gateway.start(scenario.gateway(), "gateway");
        ground.start(scenario.ground(), "ground");
    }
    scenario.run(&sleepMs, checkResults.scenario);
    checkResults.scenario.droneStackFree = drone.leastFree();
    checkResults.gatewayStackLeftWords = gateway.leastFree();
    checkResults.groundStackLeftWords = ground.leastFree();
    checkResults.scenarioStackLeftWords =
        static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(nullptr));
    onEnd();
    for (;;)
    {
        vTaskDelay(portMAX_DELAY);
    }
}

// The priority of the timers, above the objects of datalink: a turn never delays a step of the
// scenario.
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
    // Before the scheduler: their calls come once it runs.
    timers.start({.name = "timers", .priority = TIMERS_PRIORITY, .stack = timersStack});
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
