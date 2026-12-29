// telemetry-board-check: the drone of the checks of telemetry on the flight controller board, the
// ground being telemetry-ground-check on the laptop, through the gateway of the Wi-Fi module. It
// starts datalink over its UART and telemetry as the flight controller does, but its groups are
// those of the check, published each millisecond by a task at the priority of imu, in place of the
// counters of datalink. Every 10 s it logs on RTT: the longest publication of a cycle of the second
// before, on the system clock, the values of its channels computed and up to three groups
// published; what telemetry counts; and the stack left free in the object of telemetry, at its last
// send, and in the task that publishes. Its logs stay on RTT: the ground of the check takes no
// lines, and lines kept for it would be sent again every second, on the UART the records need.

#include "check_groups.hpp"
#include "load_groups.hpp"

#include "datalink/constants/bulk_constants.hpp"
#include "datalink/constants/datalink_constants.hpp"
#include "datalink/constants/link_timings.hpp"
#include "datalink/models/bulk_buffers.hpp"
#include "datalink/models/datalink_buffers.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/node_identity.hpp"
#include "datalink/models/reliable_receiver_buffers.hpp"
#include "datalink/models/reliable_sender_buffers.hpp"
#include "datalink/services/abs_bulk_link.hpp"
#include "datalink/services/bulk_lane.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/stm32f405/hardware_identity.hpp"
#include "datalink/stm32f405/usart1_link.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "datalink/types/node_id_text.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "diag/stm32f405/rtt_log_sink.hpp"
#include "telemetry.pb.h"
#include "telemetry/models/telemetry_stats.hpp"
#include "telemetry/services/abs_telemetry_uplink.hpp"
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
#include <stm32f4xx.h>
#include <task.h>

#include <act_ao/active_object.hpp>
#include <act_os/clock.hpp>
#include <act_os/thread.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>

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
/** @brief The blocks of samples kept while the ground is not heard, or has not acknowledged them:
 *         18 KB, 17 ms at a megabyte a second */
constexpr std::size_t TELEMETRY_BLOCKS = 12;
/** @brief The places of the records of descriptions kept the same way */
constexpr std::size_t DESCRIPTION_SLOTS = 16;
/** @brief The streams of the configuration: one per ground heard, so that a ground of the check
 *         started again finds one */
constexpr std::size_t CONFIG_STREAMS = NODES;

/** @brief The priority of the thread of the timers: the highest, as their calls only post */
constexpr UBaseType_t TIMERS_PRIORITY = configMAX_PRIORITIES - 1U;
/** @brief The size of the stack of the thread of the timers, in bytes */
constexpr std::size_t TIMERS_STACK_BYTES = 1024;

/** @brief The priority of the object of datalink, which also reads its UART: below the thread of
 *         the timers and the task that publishes */
constexpr UBaseType_t DATALINK_PRIORITY = configMAX_PRIORITIES - 3U;
/** @brief The size of the stack of the object of datalink, in bytes: 4 KB, as the flight
 *         controller */
constexpr std::size_t DATALINK_STACK_BYTES = 4096;

/** @brief The priority of the object of telemetry: below datalink, as the flight controller */
constexpr UBaseType_t TELEMETRY_PRIORITY = configMAX_PRIORITIES - 4U;
/** @brief The size of the stack of the object of telemetry, in bytes: 2 KB; the check logs what is
 *         left */
constexpr std::size_t TELEMETRY_STACK_BYTES = 2048;
/** @brief The stack free in the object of telemetry before its first pass: none measured */
constexpr std::uint32_t NO_STACK_MEASURED = std::numeric_limits<std::uint32_t>::max();

/** @brief The depth of the stack of the start-up task, in words: 4 KB, as the flight
 *         controller */
constexpr std::size_t START_STACK_DEPTH = 1024;
/** @brief The priority of the start-up task: below the object of datalink, which may run its first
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
constexpr std::uint32_t REPORT_SECONDS = 10; ///< The same, in seconds
constexpr std::uint32_t PERCENT = 100;
/** @brief The cycles before a line whose longest publication it logs: the second before */
constexpr std::uint32_t LONGEST_OVER = 1'000;

/**
 * @brief The uplink of telemetry, that keeps the stack the object of telemetry left free at its
 *        last pass
 * @note Its counts are read from the task that publishes, through an atomic only.
 */
class StackMeasuringUplink final : public quadrille::telemetry::AbsTelemetryUplink
{
  public:
    /** @param inner The uplink the records go to; must outlive this one */
    explicit StackMeasuringUplink(quadrille::telemetry::AbsTelemetryUplink &inner)
        : m_inner(inner)
    {
    }

    [[nodiscard]] std::span<std::uint8_t> openBlock() override
    {
        return m_inner.openBlock();
    }

    void sealBlock(std::size_t size) override
    {
        m_inner.sealBlock(size);
    }

    [[nodiscard]] bool isBehind() const override
    {
        // Asked by each pass, in the object of telemetry
        measure();
        return m_inner.isBehind();
    }

    [[nodiscard]] SendResult sendDescription(const telemetry_Description &record) override
    {
        measure();
        return m_inner.sendDescription(record);
    }

    /** @return The least stack left free in the object of telemetry, in words, since its start;
     *          NO_STACK_MEASURED before its first pass */
    [[nodiscard]] std::uint32_t stackFree() const
    {
        return m_stackFree.load();
    }

  private:
    /** @brief Keep the stack the calling thread left free: the high water mark of FreeRTOS is the
     *         least since the start of the thread */
    void measure() const
    {
        m_stackFree.store(static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(nullptr)));
    }

    quadrille::telemetry::AbsTelemetryUplink &m_inner;
    mutable std::atomic<std::uint32_t> m_stackFree{NO_STACK_MEASURED};
};

// The program lives as long as the board runs: its objects are static, made before the
// scheduler starts, but datalink, which needs the identity of the board, and what needs datalink
// started: the start-up task makes them in their place. Each object is made before the manager
// that posts to it.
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
quadrille::datalink::BulkBuffers<TELEMETRY_BLOCKS, 0> sampleBlocks;
quadrille::datalink::ReliableSenderBuffers<1, DESCRIPTION_SLOTS> descriptionSlots;
act::ao::ActiveObject<quadrille::telemetry::TelemetryEvent,
                      quadrille::telemetry::TelemetryManager::QUEUE_CAPACITY>
    telemetryThread;
act::os::ThreadStack<TELEMETRY_STACK_BYTES> telemetryStack;
quadrille::datalink::ReliableReceiverBuffers<CONFIG_STREAMS> configStreams;
/** @brief Made by the start-up task, once datalink is started */
std::optional<quadrille::datalink::BulkLane> samples;
std::optional<quadrille::telemetry::DatalinkTelemetryUplink> uplink;
std::optional<StackMeasuringUplink> measuringUplink;
std::optional<quadrille::telemetry::TelemetryManager> telemetryManager;
std::optional<quadrille::telemetry::CheckGroups> checkGroups;
std::optional<quadrille::telemetry::LoadGroups> loadGroups;
std::optional<quadrille::telemetry::TelemetryConfigReceiver> configReceiver;
std::array<StackType_t, START_STACK_DEPTH> startStack{};
StaticTask_t startTaskBuffer{};
std::array<StackType_t, PUBLISH_STACK_DEPTH> publishStack{};
StaticTask_t publishTaskBuffer{};
/** @brief The cycles of the processor no task used, since the last line of the counts */
std::atomic<std::uint32_t> spareCycles{0};
std::array<StackType_t, configMINIMAL_STACK_SIZE> spareStack{};
StaticTask_t spareTaskBuffer{};
// NOLINTEND(cppcoreguidelines-avoid-non-const-global-variables)

/** @brief The one link of the board: the UART towards the gateway of the Wi-Fi module */
const std::array<quadrille::datalink::LinkConfig, 1> links{
    {{.link = &uartLink, .timing = quadrille::datalink::UART_TIMING}}};
/** @brief The links of the bulk lane, in the order of `links` */
const std::array<quadrille::datalink::AbsBulkLink *, 1> bulkLinks{&uartLink};

/** @brief A duration in whole microseconds, for the logs */
std::int64_t microseconds(act::os::Clock::duration duration)
{
    return std::chrono::duration_cast<std::chrono::microseconds>(duration).count();
}

/** @brief The task that counts the cycles no other task uses, for the load of the processor: the
 *         lowest but the idle one. A turn of its loop longer than LONGEST_TURN was interrupted. */
void spareTask(void * /*unused*/)
{
    constexpr std::uint32_t LONGEST_TURN = 100;
    CoreDebug->DEMCR = CoreDebug->DEMCR | CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL = DWT->CTRL | DWT_CTRL_CYCCNTENA_Msk;
    std::uint32_t before = DWT->CYCCNT;
    for (;;)
    {
        const std::uint32_t now = DWT->CYCCNT;
        const std::uint32_t turn = now - before;
        before = now;
        if (turn < LONGEST_TURN)
        {
            spareCycles.fetch_add(turn, std::memory_order_relaxed);
        }
    }
}

/**
 * @brief Log the counts of the check, in the task that publishes
 * @param telemetry The telemetry, started
 * @param stackFree The least stack the object of telemetry left free, in words
 * @param longest The longest publication of a cycle over the LONGEST_OVER cycles before
 */
void logCounts(const quadrille::telemetry::TelemetryManager &telemetry,
               std::uint32_t stackFree,
               act::os::Clock::duration longest)
{
    const quadrille::diag::Logger &logger = diagManager.rootLogger();
    const quadrille::telemetry::TelemetryStats stats = telemetry.stats();
    logger.info() << "telemetry-board-check: longest publication of a cycle "
                  << microseconds(longest) << " us; processor "
                  << PERCENT -
                         (spareCycles.exchange(0) / (configCPU_CLOCK_HZ / PERCENT * REPORT_SECONDS))
                  << " % used; stack free: telemetry " << stackFree << " words, publish "
                  << uxTaskGetStackHighWaterMark(nullptr) << " words";
    logger.info() << "telemetry-board-check: config " << stats.config << ", " << stats.samplesLost
                  << " samples lost, " << stats.blocksSent << " blocks sent, "
                  << (samples.has_value() ? samples->counters().resent : 0) << " sent again";
}

/** @brief The task that publishes the groups of the check each millisecond, every cycle with its
 *         time, a cycle late published all the same; it logs the counts every REPORT_EVERY */
void publishTask(void * /*unused*/)
{
    // Made by the start-up task before this one, and never destroyed; were one missing, the task
    // would wait for ever rather than publish
    if (!checkGroups.has_value() || !loadGroups.has_value() || !telemetryManager.has_value() ||
        !measuringUplink.has_value())
    {
        for (;;)
        {
            vTaskDelay(portMAX_DELAY);
        }
    }
    quadrille::telemetry::CheckGroups &groups = *checkGroups;
    quadrille::telemetry::LoadGroups &load = *loadGroups;
    const quadrille::telemetry::TelemetryManager &telemetry = *telemetryManager;
    const StackMeasuringUplink &measuring = *measuringUplink;
    // A whole second: the periods of the rates fall on whole milliseconds of the cycles
    const act::os::Clock::time_point origin =
        std::chrono::floor<std::chrono::seconds>(clocks.logical.now());
    TickType_t wake = xTaskGetTickCount();
    act::os::Clock::duration longest{};
    for (std::uint32_t cycle = 0;; ++cycle)
    {
        // The values are computed first: only the calls of TelemetryGroup::publish() are timed,
        // by the system time of the call, never the logical time of the sample (CPP-22)
        groups.prepare(origin, cycle);
        load.prepare(origin + std::chrono::milliseconds{cycle});
        const act::os::Clock::time_point before = clocks.system.now();
        groups.publishPrepared();
        load.publishPrepared();
        const act::os::Clock::duration took = clocks.system.now() - before;
        if (cycle % REPORT_EVERY == REPORT_EVERY - LONGEST_OVER)
        {
            longest = {};
        }
        longest = std::max(longest, took);
        if (cycle % REPORT_EVERY == REPORT_EVERY - 1)
        {
            logCounts(telemetry, measuring.stackFree(), longest);
        }
        vTaskDelayUntil(&wake, CYCLE_PERIOD);
    }
}

/**
 * @brief Read the identity of the board, start datalink over its UART, then its object, then
 *        telemetry and its object with the groups of the check, then the task that publishes
 *        them, each once the one before succeeded (CPP-21)
 * @note On a failure, logs on RTT, and leaves nothing started that is not used: datalink, then
 *       its object, are stopped when telemetry is not started.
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

    quadrille::datalink::DatalinkManager &datalink = datalinkManager.emplace(clocks,
                                                                             timeManager,
                                                                             diagManager,
                                                                             datalinkThread,
                                                                             links,
                                                                             self,
                                                                             buffers.storage());
    if (!datalink.init())
    {
        logger.error() << "telemetry-board-check: datalink did not start";
        return;
    }
    datalinkThread.start(
        datalink,
        {.name = "datalink", .priority = DATALINK_PRIORITY, .stack = datalinkStack});

    // The telemetry: its samples and its descriptions go to the ground, measured, and its
    // configuration comes back through a receiver.
    quadrille::telemetry::DatalinkTelemetryUplink &telemetryUplink =
        uplink.emplace(datalink,
                       samples.emplace(datalink,
                                       bulkLinks,
                                       sampleBlocks.storage(),
                                       quadrille::datalink::BULK_UART_RETRY),
                       descriptionSlots.storage());
    StackMeasuringUplink &measuring = measuringUplink.emplace(telemetryUplink);
    quadrille::telemetry::TelemetryManager &telemetry = telemetryManager.emplace(clocks,
                                                                                 diagManager,
                                                                                 telemetryThread,
                                                                                 measuring,
                                                                                 self.start,
                                                                                 TELEMETRY_BLOCKS);
    if (!telemetry.init())
    {
        datalink.stop();
        datalinkThread.stop();
        logger.error() << "telemetry-board-check: telemetry did not start";
        return;
    }
    telemetryThread.start(
        telemetry,
        {.name = "telemetry", .priority = TELEMETRY_PRIORITY, .stack = telemetryStack});
    // The groups are made before the configuration can come, which refuses a group made after.
    checkGroups.emplace(telemetry.root());
    loadGroups.emplace(telemetry.root());
    configReceiver.emplace(datalink, telemetry, diagManager, configStreams.streams());
    xTaskCreateStatic(&publishTask,
                      "check",
                      PUBLISH_STACK_DEPTH,
                      nullptr,
                      PUBLISH_PRIORITY,
                      publishStack.data(),
                      &publishTaskBuffer);
    xTaskCreateStatic(&spareTask,
                      "spare",
                      spareStack.size(),
                      nullptr,
                      tskIDLE_PRIORITY + 1U,
                      spareStack.data(),
                      &spareTaskBuffer);
    logger.info() << "telemetry-board-check started, identity "
                  << quadrille::datalink::NodeIdText{self.id}.text();
}

/** @brief The start-up task: starts the check, then blocks for ever, while the threads of the
 *         timers, of datalink and of telemetry, and the task of the check, run */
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
    // (CPP-21). datalink is started by the start-up task, as the flight controller starts it. The
    // timers before the scheduler: their calls come once it runs.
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
