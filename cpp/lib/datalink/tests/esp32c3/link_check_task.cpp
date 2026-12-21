// The task the checks of a link of the Wi-Fi module run in, and what they share.

#include "link_check_task.hpp"

#include "link_speed_test.hpp"

#include "datalink/types/node_id.hpp"

#include <esp_random.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <algorithm>
#include <array>
#include <cinttypes>
#include <cstddef>
#include <cstdio>
#include <limits>

namespace quadrille::datalink
{
namespace
{

    /** @brief The depth of the stack of the task, in bytes, as ESP-IDF counts it */
    constexpr std::size_t TASK_STACK_DEPTH = 4096;

    /** @brief The priority of the task: below the object of datalink, so that a check never
     *         starves the link */
    constexpr UBaseType_t TASK_PRIORITY = configMAX_PRIORITIES - 6U;

    /** @brief The longest a report takes, in milliseconds: about 60 lines, each followed by a
     *         pause of 10 ms, with room to spare */
    constexpr std::uint32_t REPORT_MS = 10'000;

    /** @brief The longest wait for a job, in milliseconds: its peers, its run, its report */
    constexpr std::uint32_t JOB_TIMEOUT_MS =
        LINK_CHECK_PEER_WAIT_MS + LinkSpeedTest::RUN_BOUND_MS + REPORT_MS;

    // NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables): static, as on the board
    /** @brief Written by runLinkCheckTask() before it makes the task, which runs it */
    void (*taskJob)(){nullptr};
    StaticSemaphore_t jobEndBuffer{};
    SemaphoreHandle_t jobEnd{nullptr}; ///< Given by the task once the job is over
    std::array<StackType_t, TASK_STACK_DEPTH> taskStack{};
    StaticTask_t taskBuffer{};
    // NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

    /** @brief The task: runs the job once, tells its end, then waits for ever */
    void taskEntry(void * /*unused*/)
    {
        taskJob();
        xSemaphoreGive(jobEnd);
        vTaskSuspend(nullptr);
    }

} // namespace

LinkCheckTaskResult runLinkCheckTask(const char *check,
                                     void (*job)(),
                                     std::uint32_t &stackLeftBytes)
{
    taskJob = job;
    jobEnd = xSemaphoreCreateBinaryStatic(&jobEndBuffer);
    const TaskHandle_t task = xTaskCreateStatic(&taskEntry,
                                                check,
                                                TASK_STACK_DEPTH,
                                                nullptr,
                                                TASK_PRIORITY,
                                                taskStack.data(),
                                                &taskBuffer);
    if (xSemaphoreTake(jobEnd, pdMS_TO_TICKS(JOB_TIMEOUT_MS)) != pdTRUE)
    {
        std::printf("%s: the check did not end  FAILED\n", check);
        return LinkCheckTaskResult::NOT_ENDED;
    }
    stackLeftBytes = uxTaskGetStackHighWaterMark(task);
    return LinkCheckTaskResult::OK;
}

void sleepInLinkCheck(std::uint32_t milliseconds)
{
    vTaskDelay(std::max<TickType_t>(1, pdMS_TO_TICKS(milliseconds)));
}

std::uint32_t linkCheckStackLeftBytes()
{
    return uxTaskGetStackHighWaterMark(nullptr);
}

NodeIdentity drawLinkCheckIdentity(NodeType type)
{
    const NodeId idHigh = esp_random();
    const NodeId idLow = esp_random();
    return NodeIdentity{.id = (idHigh << std::numeric_limits<std::uint32_t>::digits) | idLow,
                        .type = type,
                        .start = esp_random()};
}

void printLinkCheckValue(const char *check, const char *name, std::uint32_t value)
{
    std::printf("%s: %-26s %10" PRIu32 "\n", check, name, value);
}

} // namespace quadrille::datalink
