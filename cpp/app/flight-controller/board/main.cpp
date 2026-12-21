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
#include "datalink/stm32f405/hardware_identity.hpp"
#include "datalink/stm32f405/usart1_link.hpp"
#include "datalink/types/datalink_wake_up.hpp"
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
#include "telemetry/types/telemetry_event.hpp"
#include "time/services/time_manager.hpp"
#include "time/stm32f405/tim5_counter.hpp"
#include "time/stm32f405/tim5_timer_manager.hpp"
#include "time/types/clocks.hpp"
#include "uart/stm32f405/usart_id.hpp"
#include "uart/stm32f405/usart_port.hpp"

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

/** @brief The priority of the thread of the timers: the highest, as their calls only post */
constexpr UBaseType_t TIMERS_PRIORITY = configMAX_PRIORITIES - 1U;

/** @brief The size of the stack of the thread of the timers, in bytes */
constexpr std::size_t TIMERS_STACK_BYTES = 1024;

/** @brief The priority of the object of datalink, which also reads its UART: below the thread of
 *         the timers */
constexpr UBaseType_t DATALINK_PRIORITY = configMAX_PRIORITIES - 3U;

/** @brief The size of the stack of the object of datalink, in bytes: 4 KB, as the task of
 *         datalink had before it */
constexpr std::size_t DATALINK_STACK_BYTES = 4096;

/** @brief The priority of the object of telemetry: below datalink, which its passes send through,
 *         as the task of telemetry had */
constexpr UBaseType_t TELEMETRY_PRIORITY = configMAX_PRIORITIES - 4U;

/** @brief The size of the stack of the object of telemetry, in bytes: 2 KB, as the task of
 *         telemetry had before it */
constexpr std::size_t TELEMETRY_STACK_BYTES = 2048;

/** @brief The depth of the stack of the start-up task, in words: 4 KB. It runs the start of
 *         datalink and its logs through GroundLogSink, about 1.4 KB used, measured on the board */
constexpr std::size_t START_STACK_DEPTH = 1024;

/** @brief The priority of the start-up task: below the object of datalink, which may run its first
 *         turn while the task adds the sink of the ground */
constexpr UBaseType_t START_PRIORITY = configMAX_PRIORITIES - 4U;

// The program lives as long as the board runs: its objects are static, made before the
// scheduler starts, but datalink, which needs the identity of the board, and the sink of the
// ground, which needs datalink started: the start-up task makes them in their place. The object
// of datalink is made before datalink, which posts to it.
// NOLINTBEGIN(cppcoreguidelines-avoid-non-const-global-variables)
quadrille::time::Tim5Counter timeCounter;
quadrille::time::TimeManager timeManager;
quadrille::time::Tim5TimerManager timers{timeCounter, quadrille::time::Tim5Counter::Channel::CH3};
act::os::ThreadStack<TIMERS_STACK_BYTES> timersStack;
/** @brief The one manager of the board, given for both clocks */
const quadrille::time::Clocks clocks{.system = timers, .logical = timers};
quadrille::diag::RttLogSink logSink;
quadrille::diag::DiagManager diagManager{clocks, logSink};
std::array<std::uint8_t, quadrille::datalink::Usart1Link::RECEIVE_RING_SIZE> uartReceiveRing{};
std::array<std::uint8_t, quadrille::datalink::Usart1Link::SEND_RING_SIZE> uartSendRing{};
quadrille::uart::UsartPort uartPort{
    quadrille::uart::UsartId::USART_1, QUADRILLE_DATALINK_UART_BAUD, uartReceiveRing, uartSendRing};
quadrille::datalink::Usart1Link uartLink{uartPort};
act::ao::ActiveObject<quadrille::datalink::DatalinkWakeUp,
                      quadrille::datalink::DatalinkManager::QUEUE_CAPACITY>
    datalinkThread;
act::os::ThreadStack<DATALINK_STACK_BYTES> datalinkStack;
quadrille::datalink::DatalinkBuffers<1, NODES, NEIGHBOURS, IN_FLIGHT, RECEIVED> buffers;
/** @brief Made by the start-up task, once the identity is read */
std::optional<quadrille::datalink::DatalinkManager> datalinkManager;
quadrille::datalink::ReliableSenderBuffers<1, KEPT_LINES> lines;
/** @brief Made by the start-up task, once datalink is started */
std::optional<quadrille::diag::GroundLogSink> groundSink;
quadrille::datalink::ReliableSenderBuffers<1, TELEMETRY_SLOTS> sampleSlots;
quadrille::datalink::ReliableSenderBuffers<1, DESCRIPTION_SLOTS> descriptionSlots;
act::ao::ActiveObject<quadrille::telemetry::TelemetryEvent,
                      quadrille::telemetry::TelemetryManager::QUEUE_CAPACITY>
    telemetryThread;
act::os::ThreadStack<TELEMETRY_STACK_BYTES> telemetryStack;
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
 * @brief Read the identity of the board, start datalink over its UART, then its object, add the
 *        sink of the ground to diag, then start telemetry, then its object, each once the one
 *        before succeeded (CPP-21)
 * @note On a failure, logs on RTT what stays on the board, and leaves nothing started that is
 *       not used: datalink, then its object, are stopped when the sink or telemetry is not
 *       started.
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

    quadrille::datalink::DatalinkManager &datalink = datalinkManager.emplace(clocks,
                                                                             timeManager,
                                                                             diagManager,
                                                                             datalinkThread,
                                                                             links,
                                                                             self,
                                                                             buffers.storage());
    if (!datalink.init())
    {
        logger.error() << "datalink did not start: the lines stay on the board";
        return;
    }
    datalinkThread.start(
        datalink,
        {.name = "datalink", .priority = DATALINK_PRIORITY, .stack = datalinkStack});

    // The lines go to the backend too, kept until it acknowledges them.
    quadrille::diag::GroundLogSink &sink = groundSink.emplace(clocks, datalink, lines.storage());
    if (diagManager.addSink(sink) != quadrille::diag::DiagManager::AddSinkResult::OK)
    {
        datalink.stop();
        datalinkThread.stop();
        logger.error() << "the sink of the ground is not added: the lines stay on the board";
        return;
    }

    // The telemetry: its records go to the backend through two senders, and its configuration
    // comes back through a receiver.
    quadrille::telemetry::DatalinkTelemetryUplink &telemetryUplink =
        uplink.emplace(datalink, sampleSlots.storage(), descriptionSlots.storage());
    quadrille::telemetry::TelemetryManager &telemetry = telemetryManager.emplace(clocks,
                                                                                 diagManager,
                                                                                 telemetryThread,
                                                                                 telemetryUplink,
                                                                                 self.start,
                                                                                 TELEMETRY_SLOTS);
    if (!telemetry.init())
    {
        datalink.stop();
        datalinkThread.stop();
        logger.error() << "telemetry did not start: the records stay on the board";
        return;
    }
    telemetryThread.start(
        telemetry,
        {.name = "telemetry", .priority = TELEMETRY_PRIORITY, .stack = telemetryStack});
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
    datalinkTelemetry->publish(clocks.logical.now(),
                               datalinkManager->counters(),
                               groundSink->counters(),
                               uplink->samplesCounters());
}

/** @brief The start-up task: starts the log of the ground and telemetry, then publishes the
 *         counters of datalink for ever, while the threads of the timers, of datalink and of
 *         telemetry run */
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
    // it. The timers before the scheduler: their calls come once it runs.
    if (!timeManager.init() || !diagManager.init())
    {
        for (;;)
        {
        }
    }
    timers.start({.name = "timers", .priority = TIMERS_PRIORITY, .stack = timersStack});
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
