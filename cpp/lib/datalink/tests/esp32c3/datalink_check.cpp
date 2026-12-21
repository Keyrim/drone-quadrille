// The check of datalink on the Wi-Fi module: three managers, drone - gateway - ground, over links
// in memory, each in its own active object, under the timers of the program and the time and the
// diag of the checks (check_managers.hpp). The scenario and the values expected are those of the
// check of the flight controller board (board_scenario.hpp).

#include "datalink_check.hpp"

#include "board_scenario.hpp"
#include "check_managers.hpp"
#include "stack_probe.hpp"

#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/active_object.hpp>
#include <act_os/thread.hpp>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <array>
#include <cinttypes>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>

namespace quadrille::datalink
{
namespace
{

    /** @brief The depth of the stack of the task of the scenario, in bytes, as ESP-IDF counts it */
    constexpr std::size_t SCENARIO_STACK_DEPTH = 2560;

    /** @brief The priority of the task of the scenario: that of the timers, above the objects of
     *         datalink, so that a turn never delays a step of the scenario */
    constexpr UBaseType_t SCENARIO_PRIORITY = configMAX_PRIORITIES - 3U;

    /** @brief The priority of the object of each node, as in the program of the gateway */
    constexpr UBaseType_t DATALINK_PRIORITY = configMAX_PRIORITIES - 5U;

    /** @brief The size of the stack of the object of each node, in bytes, as in the program of the
     *         gateway */
    constexpr std::size_t DATALINK_STACK_BYTES = 3584;

    /** @brief The longest wait for the scenario, in milliseconds: it takes about 10 s */
    constexpr std::uint32_t SCENARIO_TIMEOUT_MS = 90'000;

    /** @brief A task must leave free at least its stack divided by this: a quarter */
    constexpr std::size_t STACK_MARGIN_DIVISOR = 4;

    /** @brief The stack the calling task left free at the least, in bytes */
    std::uint32_t freeStackBytes()
    {
        return uxTaskGetStackHighWaterMark(nullptr);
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
            probe.emplace(manager, &freeStackBytes);
            object.start(manager, {.name = name, .priority = DATALINK_PRIORITY, .stack = stack});
        }

        /** @return The least stack the object left free, in bytes; 0 when it did not start */
        [[nodiscard]] std::uint32_t leastFree() const
        {
            return probe.has_value() ? probe->leastFree() : 0U;
        }
    };

    // NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables): static, as on the board
    // Before the scenario, whose managers post to them.
    NodeThread drone;
    NodeThread gateway;
    NodeThread ground;
    /** @brief Made by runBoardCheck(), with the timers of the program */
    std::optional<BoardScenario> scenario;
    volatile BoardScenarioResults results{};
    StaticSemaphore_t scenarioEndBuffer{};
    SemaphoreHandle_t scenarioEnd{nullptr}; ///< Given by the task of the scenario once it is over
    std::array<StackType_t, SCENARIO_STACK_DEPTH> scenarioStack{};
    StaticTask_t scenarioTaskBuffer{};
    // NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

    /** @brief Waits in the task of the scenario */
    void sleepMs(std::uint32_t milliseconds)
    {
        vTaskDelay(pdMS_TO_TICKS(milliseconds));
    }

    /** @brief The task of the scenario: starts the managers, then their objects, runs it once,
     *         tells its end, then waits for ever */
    void scenarioTask(void * /*unused*/)
    {
        if (scenario->start())
        {
            drone.start(scenario->drone(), "drone");
            gateway.start(scenario->gateway(), "gateway");
            ground.start(scenario->ground(), "ground");
        }
        scenario->run(&sleepMs, results);
        results.droneStackFree = drone.leastFree();
        xSemaphoreGive(scenarioEnd);
        vTaskSuspend(nullptr);
    }

    /** @brief Print one result next to the values expected, from low to high */
    bool expect(const char *name, std::int64_t value, std::int64_t low, std::int64_t high)
    {
        const bool passed = value >= low && value <= high;
        std::printf("datalink: %-22s %10" PRId64 "  expected %" PRId64 "..%" PRId64 "  %s\n",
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
        std::printf("datalink: %-22s %10" PRId64 "  expected >= %" PRId64 "  %s\n",
                    name,
                    value,
                    low,
                    passed ? "ok" : "FAILED");
        return passed;
    }

    /** @brief Print one result measured, with nothing expected */
    void show(const char *name, std::int64_t value)
    {
        std::printf("datalink: %-22s %10" PRId64 "\n", name, value);
    }

} // namespace

bool runBoardCheck(time::Clocks clocks)
{
    if (startCheckManagers(clocks) != CheckManagersResult::OK)
    {
        std::printf("datalink: init FAILED\n");
        return false;
    }
    scenario.emplace(clocks,
                     checkTime(),
                     checkDiag(clocks),
                     drone.object,
                     gateway.object,
                     ground.object);
    scenarioEnd = xSemaphoreCreateBinaryStatic(&scenarioEndBuffer);
    const TaskHandle_t task = xTaskCreateStatic(&scenarioTask,
                                                "scenario",
                                                SCENARIO_STACK_DEPTH,
                                                nullptr,
                                                SCENARIO_PRIORITY,
                                                scenarioStack.data(),
                                                &scenarioTaskBuffer);
    if (xSemaphoreTake(scenarioEnd, pdMS_TO_TICKS(SCENARIO_TIMEOUT_MS)) != pdTRUE)
    {
        std::printf("datalink: the scenario did not end  FAILED\n");
        return false;
    }

    constexpr std::int64_t groundMessages = BoardScenario::RELIABLE_MESSAGES;
    constexpr std::int64_t ackedMessages = BoardScenario::ACKED_MESSAGES;
    constexpr std::int64_t datalinkStackMin = DATALINK_STACK_BYTES / STACK_MARGIN_DIVISOR;
    constexpr std::int64_t scenarioStackMin = SCENARIO_STACK_DEPTH / STACK_MARGIN_DIVISOR;
    bool passed = true;
    passed &= expect("done", results.done, 1, 1);
    passed &= expect("groundReceived", results.groundReceived, groundMessages, groundMessages);
    passed &= expect("groundDuplicates", results.groundDuplicates, 0, 0);
    passed &= expect("ackedReceived", results.ackedReceived, ackedMessages, ackedMessages);
    passed &= expect("ackedDuplicates", results.ackedDuplicates, 0, 0);
    passed &= expect("refusedFull", results.refusedFull, 0, 0);
    passed &= expectAtLeast("logReceived", results.logReceived, 1);
    // The hop to the ground went down, longer than the drone takes to lose the ground.
    passed &= expectAtLeast("backendLost", results.backendLost, 1);
    show("relayDropped", results.relayDropped);
    show("drainMs", results.drainMs);
    passed &= expectAtLeast("droneStackLeftBytes", results.droneStackFree, datalinkStackMin);
    passed &= expectAtLeast("gatewayStackLeftBytes", gateway.leastFree(), datalinkStackMin);
    passed &= expectAtLeast("groundStackLeftBytes", ground.leastFree(), datalinkStackMin);
    passed &= expectAtLeast("scenarioStackLeftBytes",
                            uxTaskGetStackHighWaterMark(task),
                            scenarioStackMin);
    return passed;
}

} // namespace quadrille::datalink
