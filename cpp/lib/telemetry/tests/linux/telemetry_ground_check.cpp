// The ground of the checks of telemetry on the laptop: the telemetry of the backend over a link it
// cuts, its configuration set by the phases, and every row checked by CheckVerdict, under a time
// and a diag of its own, its logs on the standard output.

#include "telemetry_ground_check.hpp"

#include "check_phases.hpp"
#include "check_verdict.hpp"
#include "check_writer_factory.hpp"
#include "cut_link.hpp"

#include "datalink/constants/link_timings.hpp"
#include "datalink/linux/random_number.hpp"
#include "datalink/linux/udp_link.hpp"
#include "datalink/models/datalink_buffers.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/reliable_receiver_buffers.hpp"
#include "datalink/models/reliable_sender_buffers.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/services/node_watch.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_id_text.hpp"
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
#include <act_os/clock.hpp>
#include <act_timer/timer_manager.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <optional>
#include <string_view>
#include <system_error>
#include <thread>
#include <vector>

namespace quadrille::telemetry
{
namespace
{

    using SteadyClock = std::chrono::steady_clock;

    constexpr std::size_t NODES = 16;      ///< The nodes heard at once: the drone, and room
    constexpr std::size_t NEIGHBOURS = 16; ///< The places of its link
    constexpr std::size_t IN_FLIGHT = 32;  ///< The DATA in flight: configurations and ACKs
    /** @brief The blocks queued: the records a drone holds come at once when it joins again */
    constexpr std::size_t RECEIVED = 64;
    /** @brief The places of the sender of the configuration per drone, as the backend */
    constexpr std::size_t CONFIG_SLOTS = 18;
    /** @brief The longest wait for a flight controller: the program must end */
    constexpr std::chrono::seconds DRONE_WAIT{60};
    /** @brief The longest a configuration may take from its setting to its description */
    constexpr std::chrono::seconds APPLIED_WITHIN{1};
    /** @brief The time between two looks at what the ground received */
    constexpr std::chrono::milliseconds POLL_PERIOD{10};
    /** @brief The folder of the CSV files, in the working directory, as the backend's logs */
    constexpr const char *CSV_FOLDER = "logs";
    /** @brief The prefix of the lines of the check */
    constexpr std::string_view PREFIX = "telemetry-ground-check: ";

    /** @brief Tells the first flight controller that appears */
    class DroneWatch
    {
      public:
        /**
         * @brief Constructor: watches the flight controllers
         * @param datalink The datalink, started; must outlive the watch
         */
        explicit DroneWatch(datalink::DatalinkManager &datalink)
            : m_watch(datalink.watchNodes<&DroneWatch::onAppeared, &DroneWatch::onLost>(
                  *this, datalink::NodeType::FLIGHT_CONTROLLER))
        {
        }

        /** @brief Get the first flight controller that appeared @return It; none yet */
        [[nodiscard]] std::optional<datalink::NodeId> drone() const
        {
            if (!m_appeared.load())
            {
                return std::nullopt;
            }
            return m_drone.load();
        }

      private:
        /** @brief Keep the first flight controller, in the thread of datalink */
        void onAppeared(datalink::NodeId node)
        {
            if (!m_appeared.load())
            {
                m_drone.store(node);
                m_appeared.store(true);
            }
        }

        /** @brief Nothing: the phases see a lost drone in their rows */
        void onLost(datalink::NodeId /*node*/)
        {
        }

        std::atomic<datalink::NodeId> m_drone{0};
        std::atomic<bool> m_appeared{false};
        datalink::NodeWatch m_watch; ///< Last: it calls the methods above
    };

    /** @brief The time since a start, in milliseconds, for the logs */
    long long msSince(SteadyClock::time_point start)
    {
        return std::chrono::duration_cast<std::chrono::milliseconds>(SteadyClock::now() - start)
            .count();
    }

    /** @brief Log a report, on two lines */
    void logReport(const diag::Logger &logger,
                   std::string_view what,
                   const CheckVerdict::Report &report)
    {
        logger.info() << PREFIX << what << ": " << report.rows << " rows, " << report.lost
                      << " lost, " << report.missing << " missing, " << report.unchecked
                      << " unchecked, " << report.starts << " starts";
        logger.info() << PREFIX << what << ": wrong values " << report.wrongValues
                      << ", wrong times " << report.wrongTimes << ", twice " << report.twice
                      << ", apart " << report.apart << ", rows while off " << report.rowsWhileOff;
    }

    /**
     * @brief Wait until the drone describes the rates it applies
     * @param verdict The verdict, which the descriptions reach
     * @param applied The rates of check.fast, check.wide, check.slow
     * @param start When the configuration was set
     * @return True when they came within APPLIED_WITHIN
     */
    bool waitApplied(const CheckVerdict &verdict,
                     const std::array<std::uint16_t, 3> &applied,
                     SteadyClock::time_point start)
    {
        while (verdict.lastApplied() != applied)
        {
            if (SteadyClock::now() - start >= APPLIED_WITHIN)
            {
                return false;
            }
            std::this_thread::sleep_for(POLL_PERIOD);
        }
        return true;
    }

    /**
     * @brief Play a phase, in real time, and log what it measured
     * @return True when its configuration was applied within APPLIED_WITHIN, and the rows told
     *         samples lost only if the phase expects them
     */
    bool playPhase(const CheckPhase &phase,
                   TelemetryConfigStore &store,
                   const CheckVerdict &verdict,
                   CutLink &link,
                   const diag::Logger &logger)
    {
        const std::uint32_t lostBefore = verdict.report().lost;
        const SteadyClock::time_point start = SteadyClock::now();
        logger.info() << PREFIX << "phase " << phase.name << ", for "
                      << std::chrono::duration_cast<std::chrono::milliseconds>(phase.length).count()
                      << " ms";
        if (store.set(phase.config) != TelemetryConfigStore::SetResult::OK)
        {
            logger.error() << PREFIX << phase.name << ": the configuration is refused  FAILED";
            return false;
        }
        bool passed = waitApplied(verdict, phase.applied, start);
        if (passed)
        {
            logger.info() << PREFIX << phase.name << ": applied in " << msSince(start) << " ms";
        }
        else
        {
            logger.error() << PREFIX << phase.name << ": not applied within "
                           << APPLIED_WITHIN.count() << " s  FAILED";
        }
        if (phase.cutFor > act::os::Clock::duration{})
        {
            std::this_thread::sleep_until(start + phase.cutAt);
            link.setCut(true);
            logger.info() << PREFIX << phase.name << ": the link is cut at " << msSince(start)
                          << " ms";
            std::this_thread::sleep_until(start + phase.cutAt + phase.cutFor);
            link.setCut(false);
            logger.info() << PREFIX << phase.name << ": the link is joined at " << msSince(start)
                          << " ms";
        }
        std::this_thread::sleep_until(start + phase.length);

        const CheckVerdict::Report report = verdict.report();
        logReport(logger, phase.name, report);
        const std::uint32_t lost = report.lost - lostBefore;
        if (lost != 0 && !phase.lostExpected)
        {
            logger.error() << PREFIX << phase.name << ": " << lost
                           << " samples lost, none expected  FAILED";
            passed = false;
        }
        else if (phase.lostExpected)
        {
            logger.info() << PREFIX << phase.name << ": " << lost << " samples lost so far";
        }
        return passed;
    }

    /**
     * @brief Wait for a flight controller, play the phases against it, then set it off and wait
     *        for its last rows
     * @return True when it appeared, every phase met its expectations
     */
    bool playCheck(TelemetryConfigStore &store,
                   const CheckVerdict &verdict,
                   CutLink &link,
                   const DroneWatch &drones,
                   const diag::Logger &logger)
    {
        logger.info() << PREFIX << "waiting for a flight controller, at most " << DRONE_WAIT.count()
                      << " s";
        const SteadyClock::time_point waitStart = SteadyClock::now();
        std::optional<datalink::NodeId> drone = drones.drone();
        while (!drone.has_value())
        {
            if (SteadyClock::now() - waitStart >= DRONE_WAIT)
            {
                logger.error() << PREFIX << "no flight controller within " << DRONE_WAIT.count()
                               << " s  FAILED";
                return false;
            }
            std::this_thread::sleep_for(POLL_PERIOD);
            drone = drones.drone();
        }
        logger.info() << PREFIX << "flight controller " << datalink::NodeIdText{*drone}.text();

        bool passed = true;
        for (const CheckPhase &phase : checkPhases(false))
        {
            passed = playPhase(phase, store, verdict, link, logger) && passed;
        }

        // Every group off, so that the drone sends nothing more once the ground is gone, and the
        // next run starts from no row; not part of the verdict
        const GroundConfig off{.entries = {{.path = "root", .hz = 0}}};
        const SteadyClock::time_point offAt = SteadyClock::now();
        if (store.set(off) == TelemetryConfigStore::SetResult::OK &&
            waitApplied(verdict, {0, 0, 0}, offAt))
        {
            logger.info() << PREFIX << "the drone is set off";
        }
        else
        {
            logger.warning() << PREFIX << "the drone did not tell it is off";
        }
        std::this_thread::sleep_for(REORDER_WINDOW);
        return passed;
    }

} // namespace

bool runTelemetryGroundCheck(std::uint16_t discoveryPort)
{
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

    // The data link, on the port of the discovery, through the link the phases cut. Its thread is
    // made before it, which posts to it.
    act::ao::ActiveObject<datalink::DatalinkWakeUp, datalink::DatalinkManager::QUEUE_CAPACITY>
        thread;
    datalink::UdpLink udp{diag, discoveryPort};
    CutLink link{udp};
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
    try
    {
        thread.start(datalink, {.name = "datalink"});
    }
    catch (const std::system_error &)
    {
        datalink.stop();
        logger.error() << PREFIX << "the thread of datalink did not start  FAILED";
        return false;
    }

    // The telemetry of the backend, its writers the verdict and the CSV files. datalink and its
    // thread are stopped before any of them goes, and the store and its thread first, since it
    // sends. The thread of the store is made before it, which posts to it.
    datalink::ReliableReceiverBuffers<NODES> descriptionStreams;
    datalink::ReliableReceiverBuffers<NODES> sampleStreams;
    datalink::ReliableSenderBuffers<NODES, CONFIG_SLOTS> configSlots;
    act::ao::ActiveObject<ConfigStoreEvent, TelemetryConfigStore::QUEUE_CAPACITY> storeThread;
    TelemetryConfigStore store{clocks, datalink, diag, storeThread, configSlots.storage()};
    try
    {
        storeThread.start(store, {.name = "config-store"});
    }
    catch (const std::system_error &)
    {
        datalink.stop();
        thread.stop();
        logger.error() << PREFIX << "the thread of the store did not start  FAILED";
        return false;
    }
    CheckVerdict verdict;
    CheckWriterFactory writers{verdict, diag, std::filesystem::path{CSV_FOLDER}};
    TelemetryReceiver receiver{datalink,
                               diag,
                               writers,
                               descriptionStreams.streams(),
                               sampleStreams.streams()};
    const DroneWatch drones{datalink};

    const bool phasesPassed = playCheck(store, verdict, link, drones, logger);
    store.stop();
    storeThread.stop();
    datalink.stop();
    thread.stop();
    receiver.flush();

    const CheckVerdict::Report report = verdict.report();
    logReport(logger, "the whole check", report);
    // The long cut lost samples, so that the rows are shown to count them
    const std::vector<CheckPhase> phases = checkPhases(false);
    const bool lossExpected =
        std::ranges::any_of(phases, [](const CheckPhase &phase) { return phase.lostExpected; });
    bool passed = phasesPassed && report.passed;
    if (lossExpected && report.lost == 0)
    {
        logger.error() << PREFIX << "no sample lost: the long cut did not test the count";
        passed = false;
    }
    logger.info() << PREFIX << (passed ? "PASSED" : "FAILED");
    return passed;
}

} // namespace quadrille::telemetry
