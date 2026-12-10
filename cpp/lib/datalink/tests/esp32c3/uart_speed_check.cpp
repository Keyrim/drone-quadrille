// The speed test of the UART link on the Wi-Fi module: LinkSpeedTest over EspUartLink, with its
// EspDatalinkDriver, against the flight controller board, under the time and the diag of the
// checks (check_managers.hpp), its identity and its start number drawn by esp_random().

#include "check_managers.hpp"
#include "datalink_check.hpp"

#include "link_speed_test.hpp"
#include "speed_test_settings.hpp"

#include "datalink/constants/link_timings.hpp"
#include "datalink/esp32c3/esp_datalink_driver.hpp"
#include "datalink/esp32c3/esp_uart_link.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_type.hpp"

#include <esp_random.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <algorithm>
#include <array>
#include <cinttypes>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <optional>

namespace quadrille::datalink
{
namespace
{

    /** @brief The depth of the stack of the task of the test, in bytes, as ESP-IDF counts it: it
     *         encodes a record and a frame on it; the test prints what is left */
    constexpr std::size_t TEST_STACK_DEPTH = 4096;

    /** @brief The priority of the task of the test: below the task of datalink, so that the test
     *         never starves the link */
    constexpr UBaseType_t TEST_PRIORITY = configMAX_PRIORITIES - 6U;

    /** @brief The longest wait for the flight controller board, in milliseconds: the program of the
     *         module must end */
    constexpr std::uint32_t PEER_WAIT_MS = 60'000;

    /** @brief The longest the report takes, in milliseconds: about 60 lines, each followed by a
     *         pause of 10 ms, with room to spare */
    constexpr std::uint32_t REPORT_MS = 10'000;

    /** @brief The longest wait for the test, in milliseconds: the peer, the run, the report */
    constexpr std::uint32_t TEST_TIMEOUT_MS =
        PEER_WAIT_MS + LinkSpeedTest::RUN_BOUND_MS + REPORT_MS;

    // NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables): the objects of the test,
    // static, never destroyed: the peer may wait for the acknowledgements of its last records once
    // the test is over.
    EspUartLink link{SPEED_TEST_BAUD};
    EspDatalinkDriver driver;
    /** @brief Made by runUartSpeedTest(), once the identity is drawn */
    std::optional<LinkSpeedTest> speedTest;
    /** @brief Written by the task of the test before it gives testEnd */
    LinkSpeedTestResult result{};
    StaticSemaphore_t testEndBuffer{};
    SemaphoreHandle_t testEnd{nullptr}; ///< Given by the task of the test once it is over
    std::array<StackType_t, TEST_STACK_DEPTH> testStack{};
    StaticTask_t testTaskBuffer{};
    // NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

    /** @brief Blocks the calling task for the time asked, and for one tick at least, so that the
     *         tasks below it run: at 100 Hz, a time under 10 ms is 0 ticks */
    void sleepMs(std::uint32_t milliseconds)
    {
        vTaskDelay(std::max<TickType_t>(1, pdMS_TO_TICKS(milliseconds)));
    }

    /** @brief The task of the test: runs it once, tells its end, then waits for ever */
    void testTask(void * /*unused*/)
    {
        result = speedTest->run(&sleepMs);
        xSemaphoreGive(testEnd);
        vTaskSuspend(nullptr);
    }

    /** @brief Print one number measured, with nothing expected */
    void show(const char *name, std::uint32_t value)
    {
        std::printf("speed test: %-22s %10" PRIu32 "\n", name, value);
    }

} // namespace

bool runUartSpeedTest()
{
    if (startCheckManagers() != CheckManagersResult::OK)
    {
        std::printf("speed test: init FAILED\n");
        return false;
    }
    // The identity is two words of esp_random(), the start number one.
    const NodeId idHigh = esp_random();
    const LinkSpeedTestOptions options{
        .self = {.id = (idHigh << std::numeric_limits<std::uint32_t>::digits) | esp_random(),
                 .type = NodeType::GATEWAY,
                 .start = esp_random()},
        .peer = NodeType::FLIGHT_CONTROLLER,
        .sends = speedTestSends(NodeType::GATEWAY),
        .peerSends = speedTestSends(NodeType::FLIGHT_CONTROLLER),
        .path = SpeedTestPath::UART,
        .timing = UART_TIMING,
        .baud = SPEED_TEST_BAUD,
        .peerWaitMs = PEER_WAIT_MS,
    };
    speedTest.emplace(checkTime(), checkDiag(), driver, link, options);
    testEnd = xSemaphoreCreateBinaryStatic(&testEndBuffer);
    const TaskHandle_t task = xTaskCreateStatic(&testTask,
                                                "speed-test",
                                                TEST_STACK_DEPTH,
                                                nullptr,
                                                TEST_PRIORITY,
                                                testStack.data(),
                                                &testTaskBuffer);
    if (xSemaphoreTake(testEnd, pdMS_TO_TICKS(TEST_TIMEOUT_MS)) != pdTRUE)
    {
        std::printf("speed test: the test did not end FAILED\n");
        return false;
    }

    show("datalinkStackLeftBytes", driver.minimumFreeStackBytes());
    show("receiveStackLeftBytes", link.minimumFreeStackBytes());
    show("testStackLeftBytes", uxTaskGetStackHighWaterMark(task));
    std::printf("speed test: %s\n", result.passed ? "ok" : "FAILED");
    return result.passed;
}

} // namespace quadrille::datalink
