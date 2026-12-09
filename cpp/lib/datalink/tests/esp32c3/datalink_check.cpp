// The check of datalink on the Wi-Fi module: three managers, drone - gateway - ground, over links
// in memory, each in its own EspDatalinkDriver, under a time and a diag of the module. The
// scenario and the values expected are those of the check of the flight controller board
// (board_scenario.hpp).

#include "datalink_check.hpp"

#include "board_scenario.hpp"

#include "datalink/esp32c3/esp_datalink_driver.hpp"
#include "diag/esp32c3/usb_serial_jtag_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "time/esp32c3/esp_timer_clock_driver.hpp"
#include "time/services/time_manager.hpp"

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <array>
#include <cinttypes>
#include <cstddef>
#include <cstdint>
#include <cstdio>

namespace quadrille::datalink
{
namespace
{

    /** @brief The depth of the stack of the task of the scenario, in bytes, as ESP-IDF counts it */
    constexpr std::size_t SCENARIO_STACK_DEPTH = 2560;

    /** @brief The priority of the task of the scenario: that of the clocks, above the tasks of
     *         datalink, so that it joins and starts the nodes before a task of datalink runs */
    constexpr UBaseType_t SCENARIO_PRIORITY = configMAX_PRIORITIES - 3U;

    /** @brief The longest wait for the scenario, in milliseconds: it takes about 10 s */
    constexpr std::uint32_t SCENARIO_TIMEOUT_MS = 90'000;

    /** @brief A task must leave free at least its stack divided by this: a quarter */
    constexpr std::size_t STACK_MARGIN_DIVISOR = 4;

    // NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables): static, as on the board
    time::EspTimerClockDriver systemDriver;
    time::EspTimerClockDriver logicalDriver;
    time::TimeManager timeManager{systemDriver, logicalDriver};
    diag::UsbSerialJtagLogSink logSink;
    diag::DiagManager diagManager{timeManager, logSink};
    EspDatalinkDriver droneDriver;
    EspDatalinkDriver gatewayDriver;
    EspDatalinkDriver groundDriver;
    BoardScenario scenario{timeManager, diagManager, droneDriver, gatewayDriver, groundDriver};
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

    /** @brief The task of the scenario: runs it once, tells its end, then waits for ever */
    void scenarioTask(void * /*unused*/)
    {
        scenario.run(&sleepMs, results);
        results.droneStackFree = droneDriver.minimumFreeStackBytes();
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

bool runBoardCheck()
{
    if (!timeManager.init() || !diagManager.init())
    {
        std::printf("datalink: init FAILED\n");
        return false;
    }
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
    constexpr std::int64_t driverStackMin = EspDatalinkDriver::STACK_DEPTH / STACK_MARGIN_DIVISOR;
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
    passed &= expectAtLeast("droneStackLeftBytes", results.droneStackFree, driverStackMin);
    passed &= expectAtLeast("gatewayStackLeftBytes",
                            gatewayDriver.minimumFreeStackBytes(),
                            driverStackMin);
    passed &=
        expectAtLeast("groundStackLeftBytes", groundDriver.minimumFreeStackBytes(), driverStackMin);
    passed &= expectAtLeast("scenarioStackLeftBytes",
                            uxTaskGetStackHighWaterMark(task),
                            scenarioStackMin);
    return passed;
}

} // namespace quadrille::datalink
