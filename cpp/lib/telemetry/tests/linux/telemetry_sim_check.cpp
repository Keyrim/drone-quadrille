// The drone of the checks of telemetry on the laptop: the telemetry of the flight controller, its
// only groups those of CheckGroups, published each millisecond by a thread, until a signal.

#include "telemetry_sim_check.hpp"

#include "check_groups.hpp"
#include "load_groups.hpp"

#include "datalink/constants/bulk_constants.hpp"
#include "datalink/constants/link_timings.hpp"
#include "datalink/linux/random_number.hpp"
#include "datalink/linux/udp_link.hpp"
#include "datalink/models/bulk_buffers.hpp"
#include "datalink/models/datalink_buffers.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/reliable_receiver_buffers.hpp"
#include "datalink/models/reliable_sender_buffers.hpp"
#include "datalink/services/abs_bulk_link.hpp"
#include "datalink/services/bulk_lane.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_id_text.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/linux/stdout_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "telemetry/services/datalink_telemetry_uplink.hpp"
#include "telemetry/services/telemetry_config_receiver.hpp"
#include "telemetry/services/telemetry_manager.hpp"
#include "telemetry/types/telemetry_event.hpp"
#include "time/linux/display_offset_from_os.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/active_object.hpp>
#include <act_os/clock.hpp>
#include <act_timer/abs_timer_manager.hpp>
#include <act_timer/timer_manager.hpp>

// The POSIX signals, which <csignal> does not declare.
#include <signal.h> // NOLINT(modernize-deprecated-headers,hicpp-deprecated-headers)

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <string_view>
#include <system_error>
#include <thread>

namespace quadrille::telemetry
{
namespace
{

    constexpr std::size_t NODES = 16;      ///< The nodes heard at once: the ground, and room
    constexpr std::size_t NEIGHBOURS = 16; ///< The places of its link
    constexpr std::size_t IN_FLIGHT = 32;  ///< The DATA in flight to the ground: two windows
    /** @brief The blocks queued: each beacon of a node of the laptop comes once per interface */
    constexpr std::size_t RECEIVED = 64;
    /** @brief The blocks of samples kept while the ground is not heard, or has not acknowledged
     *         them, as the board */
    constexpr std::size_t TELEMETRY_BLOCKS = 8;
    /** @brief The places of the records of descriptions kept the same way */
    constexpr std::size_t DESCRIPTION_SLOTS = 16;
    /** @brief The streams of the configuration: one per ground heard, so that a ground of the
     *         check started again finds one */
    constexpr std::size_t CONFIG_STREAMS = NODES;
    /** @brief The prefix of the lines of the check */
    constexpr std::string_view PREFIX = "telemetry-sim-check: ";

    /**
     * @brief Block SIGINT and SIGTERM in this thread, and in each thread it makes from now on, so
     *        that the check waits for them
     * @return The signals blocked
     */
    sigset_t blockStopSignals()
    {
        sigset_t signals{};
        sigemptyset(&signals);
        sigaddset(&signals, SIGINT);
        sigaddset(&signals, SIGTERM);
        pthread_sigmask(SIG_BLOCK, &signals, nullptr);
        return signals;
    }

    /**
     * @brief Publish the groups each millisecond, every cycle with its time, until told to stop
     * @param logical The logical clock, for the origin of the cycles
     * @param groups The groups of the check
     * @param load The groups of the load
     * @param stopping Set to stop
     */
    void publishCycles(const act::timer::AbsTimerManager &logical,
                       CheckGroups &groups,
                       LoadGroups &load,
                       const std::atomic<bool> &stopping)
    {
        // A whole second: the periods of the rates fall on whole milliseconds of the cycles
        const act::os::Clock::time_point origin =
            std::chrono::floor<std::chrono::seconds>(logical.now());
        const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
        for (std::uint32_t cycle = 0; !stopping.load(); ++cycle)
        {
            groups.publish(origin, cycle);
            load.prepare(origin + std::chrono::milliseconds{cycle});
            load.publishPrepared();
            std::this_thread::sleep_until(start + std::chrono::milliseconds{cycle + 1});
        }
    }

} // namespace

SimCheckResult runTelemetrySimCheck(std::uint16_t discoveryPort)
{
    // Before any thread is made: each one inherits the mask.
    const sigset_t stopSignals = blockStopSignals();

    // The managers in the order of their dependencies, each used once its init() succeeded
    // (CPP-21). Both clocks are real time: one manager of timers for both. The timers first: a
    // thread that does not start is the one exception of the laptop (CPP-5).
    act::timer::TimerManager timers;
    try
    {
        timers.start({.name = "timers"});
    }
    catch (const std::system_error &)
    {
        // No logs yet: they read the time.
        std::cerr << PREFIX << "the thread of the timers did not start\n";
        return SimCheckResult::NOT_STARTED;
    }
    const time::Clocks clocks{.system = timers, .logical = timers};
    time::TimeManager time;
    if (!time.init())
    {
        std::cerr << PREFIX << "the time did not start\n";
        return SimCheckResult::NOT_STARTED;
    }
    time.setDisplayOffset(time::DisplayOffsetFromOs(timers));

    diag::StdoutLogSink console;
    diag::DiagManager diag{clocks, console};
    if (!diag.init())
    {
        std::cerr << PREFIX << "the logs did not start\n";
        return SimCheckResult::NOT_STARTED;
    }

    // The data link, on the port of the discovery, where the ground is found by its beacons. Its
    // thread is made before it, which posts to it.
    act::ao::ActiveObject<datalink::DatalinkWakeUp, datalink::DatalinkManager::QUEUE_CAPACITY>
        thread;
    datalink::UdpLink link{diag, discoveryPort};
    const std::array<datalink::LinkConfig, 1> links{
        {{.link = &link, .timing = datalink::UDP_TIMING}}};
    datalink::DatalinkBuffers<1, NODES, NEIGHBOURS, IN_FLIGHT, RECEIVED> buffers;
    const datalink::NodeId id = datalink::drawRandomNumber();
    const auto start = static_cast<std::uint32_t>(datalink::drawRandomNumber());
    datalink::DatalinkManager datalink{
        clocks,
        time,
        diag,
        thread,
        links,
        {.id = id, .type = datalink::NodeType::FLIGHT_CONTROLLER, .start = start},
        buffers.storage()};
    if (!datalink.init())
    {
        diag.rootLogger().error() << PREFIX << "datalink did not start";
        return SimCheckResult::NOT_STARTED;
    }
    try
    {
        thread.start(datalink, {.name = "datalink"});
    }
    catch (const std::system_error &)
    {
        datalink.stop();
        diag.rootLogger().error() << PREFIX << "the thread of datalink did not start";
        return SimCheckResult::NOT_STARTED;
    }

    // The telemetry, as the flight controller, its groups those of the check. Its thread is made
    // before it, which posts to it. datalink, then its thread, are stopped on a failure.
    const std::array<datalink::AbsBulkLink *, 1> bulkLinks{&link};
    datalink::BulkBuffers<TELEMETRY_BLOCKS, 0> sampleBlocks;
    datalink::BulkLane samples{datalink,
                               bulkLinks,
                               sampleBlocks.storage(),
                               datalink::BULK_UDP_RETRY};
    datalink::ReliableSenderBuffers<1, DESCRIPTION_SLOTS> descriptionSlots;
    DatalinkTelemetryUplink uplink{datalink, samples, descriptionSlots.storage()};
    act::ao::ActiveObject<TelemetryEvent, TelemetryManager::QUEUE_CAPACITY> telemetryThread;
    TelemetryManager telemetry{clocks, diag, telemetryThread, uplink, start, TELEMETRY_BLOCKS};
    if (!telemetry.init())
    {
        datalink.stop();
        thread.stop();
        return SimCheckResult::NOT_STARTED;
    }
    try
    {
        telemetryThread.start(telemetry, {.name = "telemetry"});
    }
    catch (const std::system_error &)
    {
        datalink.stop();
        thread.stop();
        diag.rootLogger().error() << PREFIX << "the thread of telemetry did not start";
        return SimCheckResult::NOT_STARTED;
    }
    // The groups are made before the configuration can come, which refuses a group made after.
    CheckGroups groups{telemetry.root()};
    LoadGroups load{telemetry.root()};
    datalink::ReliableReceiverBuffers<CONFIG_STREAMS> configStreams;
    const TelemetryConfigReceiver configReceiver{datalink,
                                                 telemetry,
                                                 diag,
                                                 configStreams.streams()};

    diag.rootLogger().info() << PREFIX << "started, identity " << datalink::NodeIdText{id}.text();

    // The threads of the timers, of the data link and of telemetry do the work; one more
    // publishes the groups, until SIGINT or SIGTERM.
    std::atomic<bool> stopping{false};
    std::thread publisher;
    // std::thread throws when the OS cannot make a thread (CPP-5): logged, and what started stops
    try
    {
        publisher = std::thread{[&clocks, &groups, &load, &stopping] {
            publishCycles(clocks.logical, groups, load, stopping);
        }};
    }
    catch (const std::system_error &error)
    {
        diag.rootLogger().error() << PREFIX << "no thread to publish: " << error.what();
        telemetry.stop();
        telemetryThread.stop();
        datalink.stop();
        thread.stop();
        return SimCheckResult::NOT_STARTED;
    }
    int signal = 0;
    sigwait(&stopSignals, &signal);
    diag.rootLogger().info() << PREFIX << "stopping";
    stopping.store(true);
    publisher.join();
    // Nothing publishes any more: telemetry, then its thread, which handles what it accepted,
    // before the groups it holds go, and before datalink, which its passes send through. Then
    // datalink, then its thread: a turn asked runs, on links stopped.
    telemetry.stop();
    telemetryThread.stop();
    datalink.stop();
    thread.stop();
    return SimCheckResult::OK;
}

} // namespace quadrille::telemetry
