// The ground of the check of the load of telemetry on the laptop: the telemetry of the backend, its
// rows counted and checked by LoadTally, under a time and a diag of its own, its logs on the
// standard output.

#include "telemetry_load_check.hpp"

#include "drone_watch.hpp"
#include "load_groups.hpp"
#include "load_tally.hpp"

#include "datalink/constants/bulk_constants.hpp"
#include "datalink/constants/link_timings.hpp"
#include "datalink/linux/random_number.hpp"
#include "datalink/linux/udp_link.hpp"
#include "datalink/models/bulk_buffers.hpp"
#include "datalink/models/bulk_counters.hpp"
#include "datalink/models/datalink_buffers.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/reliable_receiver_buffers.hpp"
#include "datalink/models/reliable_sender_buffers.hpp"
#include "datalink/services/abs_bulk_link.hpp"
#include "datalink/services/bulk_lane.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/linux/stdout_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "telemetry/constants/telemetry_timings.hpp"
#include "telemetry/linux/config_store_event.hpp"
#include "telemetry/linux/ground_config.hpp"
#include "telemetry/linux/telemetry_config_store.hpp"
#include "telemetry/linux/telemetry_receiver.hpp"
#include "time/linux/display_offset_from_os.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/active_object.hpp>
#include <act_timer/timer_manager.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>

namespace quadrille::telemetry
{
namespace
{

    using SteadyClock = std::chrono::steady_clock;

    constexpr std::size_t NODES = 16;      ///< The nodes heard at once: the drone, and room
    constexpr std::size_t NEIGHBOURS = 16; ///< The places of its link
    constexpr std::size_t IN_FLIGHT = 32;  ///< The DATA in flight: configurations and ACKs
    constexpr std::size_t RECEIVED = 64;   ///< The blocks queued
    /** @brief The places of the sender of the configuration per drone, as the backend */
    constexpr std::size_t CONFIG_SLOTS = 18;
    constexpr std::chrono::seconds DRONE_WAIT{60}; ///< The longest wait for a flight controller
    /** @brief The longest a configuration may take from its setting to its description: that of the
     *         500 channels of the load takes one to two seconds */
    constexpr std::chrono::seconds APPLIED_WITHIN{5};
    constexpr std::chrono::milliseconds POLL_PERIOD{10}; ///< Between two looks at what came
    /** @brief What the load is given to settle, once its first rows are written */
    constexpr std::chrono::milliseconds SETTLING{500};
    constexpr double BYTES_PER_KB = 1000.0;
    constexpr std::string_view PREFIX = "telemetry-load-check: "; ///< Of the lines of the check

    /** @brief The rate of the counts between two reports, in KB/s, rounded */
    std::uint32_t rateKb(const LoadTally::Report &before,
                         const LoadTally::Report &after,
                         SteadyClock::duration elapsed)
    {
        const double seconds = std::chrono::duration<double>{elapsed}.count();
        return static_cast<std::uint32_t>(
            static_cast<double>(after.countBytes - before.countBytes) / BYTES_PER_KB / seconds);
    }

    /** @brief Wait until the drone tells as many groups of the load on */
    bool waitGroupsOn(const LoadTally &tally, std::size_t groups)
    {
        const SteadyClock::time_point end = SteadyClock::now() + APPLIED_WITHIN;
        while (tally.report().groupsOn != groups && SteadyClock::now() < end)
        {
            std::this_thread::sleep_for(POLL_PERIOD);
        }
        return tally.report().groupsOn == groups;
    }

    /** @brief Turn the load on for its time, log what comes, then turn the drone off */
    bool playLoad(TelemetryConfigStore &store,
                  const LoadTally &tally,
                  const LoadCheckOptions &options,
                  const diag::Logger &logger)
    {
        GroundConfig load;
        for (std::size_t group = 0; group < options.groups; ++group)
        {
            load.entries.push_back(
                {.path = std::string{"load."} + LoadGroups::NAMES.at(group), .hz = LoadGroups::HZ});
        }
        if (store.set(load) != TelemetryConfigStore::SetResult::OK ||
            !waitGroupsOn(tally, options.groups))
        {
            logger.error() << PREFIX << "the drone did not apply the load";
            return false;
        }
        // The rows are written once REORDER_WINDOW older than the newest: the measure starts after.
        std::this_thread::sleep_for(REORDER_WINDOW + SETTLING);
        const SteadyClock::time_point start = SteadyClock::now();
        const LoadTally::Report first = tally.report();
        LoadTally::Report last = first;
        std::uint32_t slowest = 0;
        for (std::chrono::seconds second{1}; second <= options.length; ++second)
        {
            std::this_thread::sleep_until(start + second);
            const LoadTally::Report now = tally.report();
            const std::uint32_t rate = rateKb(last, now, std::chrono::seconds{1});
            slowest = second.count() == 1 ? rate : std::min(slowest, rate);
            logger.info() << PREFIX << second.count() << " s: " << rate << " KB/s, " << now.lost
                          << " samples lost, " << now.missing << " missing, " << now.wrongValues
                          << " wrong values";
            last = now;
        }
        logger.info() << PREFIX << options.groups << " groups of " << LoadGroups::CHANNELS
                      << " channels at " << LoadGroups::HZ
                      << " Hz: " << rateKb(first, last, SteadyClock::now() - start)
                      << " KB/s of counts on average, " << slowest << " in the slowest second";

        const GroundConfig off{.entries = {{.path = "root", .hz = 0}}};
        if (store.set(off) != TelemetryConfigStore::SetResult::OK || !waitGroupsOn(tally, 0))
        {
            logger.warning() << PREFIX << "the drone did not tell it is off";
        }
        return true;
    }

} // namespace

bool runTelemetryLoadCheck(std::uint16_t discoveryPort, const LoadCheckOptions &options)
{
    // The managers in the order of their dependencies, each used once its init() succeeded
    // (CPP-21), as telemetry-ground-check.
    act::timer::TimerManager timers;
    try
    {
        timers.start({.name = "timers"});
    }
    catch (const std::system_error &)
    {
        // No logs yet: they read the time.
        std::cerr << PREFIX << "the thread of the timers did not start  FAILED\n";
        return false;
    }
    const time::Clocks clocks{.system = timers, .logical = timers};
    time::TimeManager time;
    if (!time.init())
    {
        std::cerr << PREFIX << "the time did not start  FAILED\n";
        return false;
    }
    time.setDisplayOffset(time::DisplayOffsetFromOs(timers));

    diag::StdoutLogSink console;
    diag::DiagManager diag{clocks, console};
    if (!diag.init())
    {
        std::cerr << PREFIX << "the logs did not start  FAILED\n";
        return false;
    }
    const diag::Logger &logger = diag.rootLogger();

    // The data link, on the port of the discovery, as the backend. Its thread is made before it,
    // which posts to it.
    act::ao::ActiveObject<datalink::DatalinkWakeUp, datalink::DatalinkManager::QUEUE_CAPACITY>
        thread;
    datalink::UdpLink link{diag, discoveryPort};
    const std::array<datalink::LinkConfig, 1> links{
        {{.link = &link, .timing = datalink::UDP_TIMING}}};
    datalink::DatalinkBuffers<1, NODES, NEIGHBOURS, IN_FLIGHT, RECEIVED> buffers;
    datalink::DatalinkManager datalink{
        clocks,
        time,
        diag,
        thread,
        links,
        {.id = datalink::drawRandomNumber(),
         .type = datalink::NodeType::BACKEND,
         .start = static_cast<std::uint32_t>(datalink::drawRandomNumber())},
        buffers.storage()};
    if (!datalink.init())
    {
        logger.error() << PREFIX << "datalink did not start  FAILED";
        return false;
    }
    // The telemetry of the backend, its writers the tally. datalink and its thread are stopped
    // before any of them goes, and the store and its thread first, since it sends.
    act::ao::ActiveObject<ConfigStoreEvent, TelemetryConfigStore::QUEUE_CAPACITY> storeThread;
    datalink::ReliableSenderBuffers<NODES, CONFIG_SLOTS> configSlots;
    TelemetryConfigStore store{clocks, datalink, diag, storeThread, configSlots.storage()};
    try
    {
        thread.start(datalink, {.name = "datalink"});
        storeThread.start(store, {.name = "config-store"});
    }
    catch (const std::system_error &)
    {
        datalink.stop();
        thread.stop();
        logger.error() << PREFIX << "a thread did not start  FAILED";
        return false;
    }
    datalink::ReliableReceiverBuffers<NODES> descriptionStreams;
    const std::array<datalink::AbsBulkLink *, 1> bulkLinks{&link};
    datalink::BulkBuffers<datalink::MAX_BULK_SLOTS, NODES> sampleBlocks;
    datalink::BulkLane samples{datalink,
                               bulkLinks,
                               sampleBlocks.storage(),
                               datalink::BULK_UDP_RETRY};
    LoadTally tally;
    TelemetryReceiver receiver{datalink, samples, diag, tally, descriptionStreams.streams()};
    const DroneWatch drones{datalink};

    logger.info() << PREFIX << "waiting for a flight controller, at most " << DRONE_WAIT.count()
                  << " s";
    bool passed = drones.waitDrone(DRONE_WAIT).has_value();
    if (passed)
    {
        passed = playLoad(store, tally, options, logger);
    }
    else
    {
        logger.error() << PREFIX << "no flight controller";
    }
    std::this_thread::sleep_for(REORDER_WINDOW);
    store.stop();
    storeThread.stop();
    datalink.stop();
    thread.stop();
    receiver.flush();

    const LoadTally::Report report = tally.report();
    const datalink::BulkCounters blocks = samples.counters();
    logger.info() << PREFIX << report.samples << " samples, " << report.lost << " lost, "
                  << report.missing << " missing, " << report.wrongValues << " wrong values";
    logger.info() << PREFIX << blocks.received << " blocks, " << blocks.duplicates << " twice, "
                  << blocks.missing << " missing, " << blocks.noPlace << " with no place, "
                  << blocks.droppedCrc << " damaged";
    passed = passed && report.samples != 0 && report.lost == 0 && report.missing == 0 &&
             report.wrongValues == 0 && blocks.missing == 0;
    logger.info() << PREFIX << (passed ? "PASSED" : "FAILED");
    return passed;
}

} // namespace quadrille::telemetry
