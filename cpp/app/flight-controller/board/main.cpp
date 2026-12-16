// flight-controller, board variant: the flight software on the flight controller board. Its logs
// go to RTT, and to the backend through the Wi-Fi module, by the reliable delivery, and so does its
// telemetry.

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
#include "diag/services/ground_log_sink.hpp"
#include "diag/services/logger.hpp"
#include "diag/stm32f405/rtt_log_sink.hpp"
#include "telemetry/services/datalink_telemetry.hpp"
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
#include <task.h>

#include <array>
#include <cstddef>
#include <optional>

namespace
{

/** @brief The nodes the table holds: the backend, the gateway, and room to spare */
constexpr std::size_t NODES = 16;
constexpr std::size_t NEIGHBOURS = 1; ///< The UART has one other end: the gateway
/** @brief The DATA in flight on the link layer: the window of its one neighbour */
constexpr std::size_t IN_FLIGHT = quadrille::datalink::MAX_IN_FLIGHT_PER_NEIGHBOUR;
/** @brief The blocks queued for the thread: a window of DATA of the gateway, and the ACK of a
 *         window of its own */
constexpr std::size_t RECEIVED = 2 * quadrille::datalink::MAX_IN_FLIGHT_PER_NEIGHBOUR;
/** @brief The lines kept while the backend is not heard, or has not acknowledged them */
constexpr std::size_t KEPT_LINES = 64;
/** @brief The places of the records of samples kept while the backend is not heard, or has not
 *         acknowledged them */
constexpr std::size_t TELEMETRY_SLOTS = 64;
/** @brief The places of the records of descriptions kept the same way */
constexpr std::size_t DESCRIPTION_SLOTS = 4;
/** @brief The time between two publications of the counters of datalink */
constexpr TickType_t COUNTERS_PERIOD = pdMS_TO_TICKS(100);

/** @brief The depth of the stack of the start-up task, in words: 4 KB. It runs the start of
 *         datalink and its logs through GroundLogSink, about 1.4 KB used, measured on the board */
constexpr std::size_t START_STACK_DEPTH = 1024;

/** @brief The priority of the start-up task: below the task of datalink, which may run its first
 *         turn while the task starts it */
constexpr UBaseType_t START_PRIORITY = configMAX_PRIORITIES - 4U;

// The program lives as long as the board runs: its objects are static, made before the
// scheduler starts, but datalink, which needs the identity of the board, and the sink of the
// ground, which needs datalink started: the start-up task makes them in their place.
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
quadrille::datalink::ReliableSenderBuffers<1, KEPT_LINES> lines;
/** @brief Made by the start-up task, once datalink is started */
std::optional<quadrille::diag::GroundLogSink> groundSink;
quadrille::datalink::ReliableSenderBuffers<1, TELEMETRY_SLOTS> sampleSlots;
quadrille::datalink::ReliableSenderBuffers<1, DESCRIPTION_SLOTS> descriptionSlots;
quadrille::telemetry::FreeRtosTelemetryDriver telemetryDriver;
quadrille::datalink::ReliableReceiverBuffers<NODES> configStreams;
/** @brief Made by the start-up task, once the sink of the ground is added */
std::optional<quadrille::telemetry::DatalinkTelemetryUplink> uplink;
std::optional<quadrille::telemetry::TelemetryManager> telemetryManager;
std::optional<quadrille::telemetry::DatalinkTelemetry> datalinkTelemetry;
std::optional<quadrille::telemetry::TelemetryConfigReceiver> configReceiver;
std::array<StackType_t, START_STACK_DEPTH> startStack{};
StaticTask_t startTaskBuffer{};
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

/** @brief The one link of the board: the UART towards the gateway of the Wi-Fi module */
const std::array<quadrille::datalink::LinkConfig, 1> links{
    {{.link = &uartLink, .timing = quadrille::datalink::UART_TIMING}}};

/**
 * @brief Read the identity of the board, start datalink over its UART, add the sink of the ground
 *        to diag, then start telemetry, each once the one before succeeded (CPP-21)
 * @note On a failure, logs on RTT what stays on the board, and leaves nothing started that is
 *       not used: datalink is stopped when the sink or telemetry is not started.
 */
void startGroundLog()
{
    const quadrille::diag::Logger &logger = diagManager.rootLogger();
    quadrille::datalink::NodeIdentity self{};
    if (quadrille::datalink::readHardwareIdentity(quadrille::datalink::NodeType::FLIGHT_CONTROLLER,
                                                  self) !=
        quadrille::datalink::ReadIdentityResult::OK)
    {
        logger.error() << "no start number, the RNG gave no word: the lines stay on the board";
        return;
    }

    quadrille::datalink::DatalinkManager &datalink =
        datalinkManager.emplace(timeManager, diagManager, driver, links, self, buffers.storage());
    if (!datalink.init())
    {
        logger.error() << "datalink did not start: the lines stay on the board";
        return;
    }

    // The lines go to the backend too, kept until it acknowledges them.
    quadrille::diag::GroundLogSink &sink =
        groundSink.emplace(timeManager, datalink, lines.storage());
    if (diagManager.addSink(sink) != quadrille::diag::DiagManager::AddSinkResult::OK)
    {
        datalink.stop();
        logger.error() << "the sink of the ground is not added: the lines stay on the board";
        return;
    }

    // The telemetry: its records go to the backend through two senders, and its configuration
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
        logger.error() << "telemetry did not start: the records stay on the board";
        return;
    }
    // The groups are made before the configuration can come, which refuses a group made after.
    datalinkTelemetry.emplace(telemetry.root(), links.size());
    configReceiver.emplace(datalink, telemetry, diagManager, configStreams.streams());
    logger.info() << "flight-controller-board started, identity "
                  << quadrille::datalink::NodeIdText{self.id}.text();
}

/** @brief Publish the counters of datalink, once telemetry is started */
void publishCounters()
{
    if (!datalinkTelemetry.has_value() || !datalinkManager.has_value() || !groundSink.has_value() ||
        !uplink.has_value())
    {
        return;
    }
    datalinkTelemetry->publish(timeManager.now<quadrille::time::LogicalClock>(),
                               datalinkManager->counters(),
                               groundSink->counters(),
                               uplink->samplesCounters());
}

/** @brief The start-up task: starts the log of the ground and telemetry, then publishes the
 *         counters of datalink for ever, while the tasks of datalink and of telemetry run */
void startTask(void * /*unused*/)
{
    startGroundLog();
    for (;;)
    {
        vTaskDelay(COUNTERS_PERIOD);
        publishCounters();
    }
}

} // namespace

int main()
{
    // The managers in the order of their dependencies, each used once its init() succeeded
    // (CPP-21). datalink is started by the start-up task, as the speed check of the board starts
    // it.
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
