// telemetry-board-check: the drone of the checks of telemetry on the flight controller board, the
// ground being telemetry-ground-check on the laptop, through the gateway of the Wi-Fi module. It
// starts datalink over its UART and telemetry as the flight controller does, but its groups are
// those of the check, published each millisecond by a task at the priority of imu, in place of the
// counters of datalink. Every 10 s it logs on RTT: the longest publication of a cycle of the second
// before, on the system clock, the values of its channels computed and up to three groups
// published; what telemetry counts; and the stack left free in the task of telemetry and in the
// task that publishes. Its logs stay on RTT: the ground of the check takes no lines, and lines
// kept for it would be sent again every second, on the UART the records need.

#include "check_groups.hpp"

#include "datalink/constants/datalink_constants.hpp"
#include "datalink/constants/link_timings.hpp"
#include "datalink/models/datalink_buffers.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/node_identity.hpp"
#include "datalink/models/reliable_receiver_buffers.hpp"
#include "datalink/models/reliable_sender_buffers.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/stm32f405/freertos_datalink_driver.hpp"
#include "datalink/stm32f405/hardware_identity.hpp"
#include "datalink/stm32f405/usart1_link.hpp"
#include "datalink/types/node_id_text.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "diag/stm32f405/rtt_log_sink.hpp"
#include "telemetry/models/telemetry_stats.hpp"
#include "telemetry/services/datalink_telemetry_uplink.hpp"
#include "telemetry/services/telemetry_config_receiver.hpp"
#include "telemetry/services/telemetry_manager.hpp"
#include "telemetry/stm32f405/freertos_telemetry_driver.hpp"
#include "time/services/time_manager.hpp"
#include "time/stm32f405/freertos_clock_driver.hpp"
#include "time/stm32f405/tim5_counter.hpp"
#include "time/types/clocks.hpp"

#include <FreeRTOS.h> // IWYU pragma: keep, task.h needs it first
#include <FreeRTOSConfig.h>
#include <portmacro.h>
#include <projdefs.h>
#include <task.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace
{

/** @brief The nodes the table holds: the ground, the gateway, and room to spare */
constexpr std::size_t NODES = 16;
constexpr std::size_t NEIGHBOURS = 1; ///< The UART has one other end: the gateway
/** @brief The DATA in flight on the link layer: the window of its one neighbour */
constexpr std::size_t IN_FLIGHT = quadrille::datalink::MAX_IN_FLIGHT_PER_NEIGHBOUR;
/** @brief The blocks queued for the thread: a window of DATA of the gateway, and the ACK of a
 *         window of its own */
constexpr std::size_t RECEIVED = 2 * quadrille::datalink::MAX_IN_FLIGHT_PER_NEIGHBOUR;
/** @brief The places of the records of samples kept while the ground is not heard, or has not
 *         acknowledged them, as the flight controller */
constexpr std::size_t TELEMETRY_SLOTS = 64;
/** @brief The places of the records of descriptions kept the same way */
constexpr std::size_t DESCRIPTION_SLOTS = 4;
/** @brief The streams of the configuration: one per ground heard, so that a ground of the check
 *         started again finds one */
constexpr std::size_t CONFIG_STREAMS = NODES;

/** @brief The depth of the stack of the start-up task, in words: 4 KB, as the flight
 *         controller */
constexpr std::size_t START_STACK_DEPTH = 1024;
/** @brief The priority of the start-up task: below the task of datalink, which may run its first
 *         turn while the task starts it */
constexpr UBaseType_t START_PRIORITY = configMAX_PRIORITIES - 4U;

/** @brief The depth of the stack of the task that publishes, in words: 2 KB, its log lines
 *         included; the check logs what is left */
constexpr std::size_t PUBLISH_STACK_DEPTH = 512;
/** @brief The priority of the task that publishes: that of imu, whose groups it stands for */
constexpr UBaseType_t PUBLISH_PRIORITY = configMAX_PRIORITIES - 2U;
/** @brief The time between two cycles: a millisecond */
constexpr TickType_t CYCLE_PERIOD = pdMS_TO_TICKS(1);
/** @brief The cycles between two lines of the counts: 10 s */
constexpr std::uint32_t REPORT_EVERY = 10'000;
/** @brief The cycles before a line whose longest publication it logs: the second before */
constexpr std::uint32_t LONGEST_OVER = 1'000;

// The program lives as long as the board runs: its objects are static, made before the
// scheduler starts, but datalink, which needs the identity of the board, and what needs datalink
// started: the start-up task makes them in their place.
// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
quadrille::time::Tim5Counter timeCounter;
quadrille::time::FreeRtosClockDriver systemClockDriver{timeCounter,
                                                       quadrille::time::Tim5Counter::Channel::CH1};
quadrille::time::FreeRtosClockDriver logicalClockDriver{timeCounter,
                                                        quadrille::time::Tim5Counter::Channel::CH2};
quadrille::time::TimeManager timeManager{systemClockDriver, logicalClockDriver};
quadrille::diag::RttLogSink logSink;
quadrille::diag::DiagManager diagManager{timeManager, logSink};
quadrille::datalink::Usart1Link uartLink{QUADRILLE_DATALINK_UART_BAUD};
quadrille::datalink::FreeRtosDatalinkDriver driver;
quadrille::datalink::DatalinkBuffers<1, NODES, NEIGHBOURS, IN_FLIGHT, RECEIVED> buffers;
/** @brief Made by the start-up task, once the identity is read */
std::optional<quadrille::datalink::DatalinkManager> datalinkManager;
quadrille::datalink::ReliableSenderBuffers<1, TELEMETRY_SLOTS> sampleSlots;
quadrille::datalink::ReliableSenderBuffers<1, DESCRIPTION_SLOTS> descriptionSlots;
quadrille::telemetry::FreeRtosTelemetryDriver telemetryDriver;
quadrille::datalink::ReliableReceiverBuffers<CONFIG_STREAMS> configStreams;
/** @brief Made by the start-up task, once datalink is started */
std::optional<quadrille::telemetry::DatalinkTelemetryUplink> uplink;
std::optional<quadrille::telemetry::TelemetryManager> telemetryManager;
std::optional<quadrille::telemetry::CheckGroups> checkGroups;
std::optional<quadrille::telemetry::TelemetryConfigReceiver> configReceiver;
std::array<StackType_t, START_STACK_DEPTH> startStack{};
StaticTask_t startTaskBuffer{};
std::array<StackType_t, PUBLISH_STACK_DEPTH> publishStack{};
StaticTask_t publishTaskBuffer{};
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

/** @brief The one link of the board: the UART towards the gateway of the Wi-Fi module */
const std::array<quadrille::datalink::LinkConfig, 1> links{
    {{.link = &uartLink, .timing = quadrille::datalink::UART_TIMING}}};

/** @brief A duration in whole microseconds, for the logs */
std::int64_t microseconds(quadrille::time::Duration duration)
{
    return std::chrono::duration_cast<std::chrono::microseconds>(duration).count();
}

/**
 * @brief Log the counts of the check, in the task that publishes
 * @param telemetry The telemetry, started
 * @param longest The longest publication of a cycle over the LONGEST_OVER cycles before
 */
void logCounts(const quadrille::telemetry::TelemetryManager &telemetry,
               quadrille::time::Duration longest)
{
    const quadrille::diag::Logger &logger = diagManager.rootLogger();
    const quadrille::telemetry::TelemetryStats stats = telemetry.stats();
    logger.info() << "telemetry-board-check: longest publication of a cycle "
                  << microseconds(longest) << " us; stack free: telemetry "
                  << telemetryDriver.minimumFreeStackWords() << " words, publish "
                  << uxTaskGetStackHighWaterMark(nullptr) << " words";
    logger.info() << "telemetry-board-check: config " << stats.config << ", longest send "
                  << microseconds(stats.longestSend) << " us, " << stats.samplesLost
                  << " samples lost, " << stats.queueDropped << " dropped by the queue, "
                  << stats.recordsSent << " records sent";
}

/** @brief The task that publishes the groups of the check each millisecond, every cycle with its
 *         time, a cycle late published all the same; it logs the counts every REPORT_EVERY */
void publishTask(void * /*unused*/)
{
    // Made by the start-up task before this one, and never destroyed; were one missing, the task
    // would wait for ever rather than publish
    if (!checkGroups.has_value() || !telemetryManager.has_value())
    {
        for (;;)
        {
            vTaskDelay(portMAX_DELAY);
        }
    }
    quadrille::telemetry::CheckGroups &groups = *checkGroups;
    const quadrille::telemetry::TelemetryManager &telemetry = *telemetryManager;
    // A whole second: the periods of the rates fall on whole milliseconds of the cycles
    const quadrille::time::TimePoint<quadrille::time::LogicalClock> origin =
        std::chrono::floor<std::chrono::seconds>(timeManager.now<quadrille::time::LogicalClock>());
    TickType_t wake = xTaskGetTickCount();
    quadrille::time::Duration longest{};
    for (std::uint32_t cycle = 0;; ++cycle)
    {
        // The values are computed first: only the calls of TelemetryGroup::publish() are timed,
        // by the system time of the call, never the logical time of the sample (CPP-22)
        groups.prepare(origin, cycle);
        const auto before = timeManager.now<quadrille::time::SystemClock>();
        groups.publishPrepared();
        const quadrille::time::Duration took =
            timeManager.now<quadrille::time::SystemClock>() - before;
        if (cycle % REPORT_EVERY == REPORT_EVERY - LONGEST_OVER)
        {
            longest = {};
        }
        longest = std::max(longest, took);
        if (cycle % REPORT_EVERY == REPORT_EVERY - 1)
        {
            logCounts(telemetry, longest);
        }
        vTaskDelayUntil(&wake, CYCLE_PERIOD);
    }
}

/**
 * @brief Read the identity of the board, start datalink over its UART, then telemetry with the
 *        groups of the check, then the task that publishes them, each once the one before
 *        succeeded (CPP-21)
 * @note On a failure, logs on RTT, and leaves nothing started that is not used: datalink is
 *       stopped when telemetry is not started.
 */
void startCheck()
{
    const quadrille::diag::Logger &logger = diagManager.rootLogger();
    quadrille::datalink::NodeIdentity self{};
    if (quadrille::datalink::readHardwareIdentity(quadrille::datalink::NodeType::FLIGHT_CONTROLLER,
                                                  self) !=
        quadrille::datalink::ReadIdentityResult::OK)
    {
        logger.error() << "telemetry-board-check: no start number, the RNG gave no word";
        return;
    }

    quadrille::datalink::DatalinkManager &datalink =
        datalinkManager.emplace(timeManager, diagManager, driver, links, self, buffers.storage());
    if (!datalink.init())
    {
        logger.error() << "telemetry-board-check: datalink did not start";
        return;
    }

    // The telemetry: its records go to the ground through two senders, and its configuration
    // comes back through a receiver.
    quadrille::telemetry::DatalinkTelemetryUplink &telemetryUplink =
        uplink.emplace(datalink, sampleSlots.storage(), descriptionSlots.storage());
    quadrille::telemetry::TelemetryManager &telemetry = telemetryManager.emplace(timeManager,
                                                                                 diagManager,
                                                                                 telemetryDriver,
                                                                                 telemetryUplink,
                                                                                 self.start,
                                                                                 TELEMETRY_SLOTS);
    if (!telemetry.init())
    {
        datalink.stop();
        logger.error() << "telemetry-board-check: telemetry did not start";
        return;
    }
    // The groups are made before the configuration can come, which refuses a group made after.
    checkGroups.emplace(telemetry.root());
    configReceiver.emplace(datalink, telemetry, diagManager, configStreams.streams());
    xTaskCreateStatic(&publishTask,
                      "check",
                      PUBLISH_STACK_DEPTH,
                      nullptr,
                      PUBLISH_PRIORITY,
                      publishStack.data(),
                      &publishTaskBuffer);
    logger.info() << "telemetry-board-check started, identity "
                  << quadrille::datalink::NodeIdText{self.id}.text();
}

/** @brief The start-up task: starts the check, then blocks for ever, while the tasks of datalink,
 *         of telemetry and of the check run */
void startTask(void * /*unused*/)
{
    startCheck();
    for (;;)
    {
        vTaskDelay(portMAX_DELAY);
    }
}

} // namespace

int main()
{
    // The managers in the order of their dependencies, each used once its init() succeeded
    // (CPP-21). datalink is started by the start-up task, as the flight controller starts it.
    if (!timeManager.init() || !diagManager.init())
    {
        for (;;)
        {
        }
    }
    xTaskCreateStatic(&startTask,
                      "start",
                      START_STACK_DEPTH,
                      nullptr,
                      START_PRIORITY,
                      startStack.data(),
                      &startTaskBuffer);
    vTaskStartScheduler();
    // Reached only when FreeRTOS cannot start.
    for (;;)
    {
    }
}
