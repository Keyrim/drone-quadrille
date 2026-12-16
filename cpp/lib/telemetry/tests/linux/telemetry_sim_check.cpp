// The drone of the checks of telemetry on the laptop: the telemetry of the flight controller, its
// only groups those of CheckGroups, published each millisecond by a thread, until a signal.

#include "telemetry_sim_check.hpp"

#include "check_groups.hpp"

#include "datalink/constants/link_timings.hpp"
#include "datalink/linux/random_number.hpp"
#include "datalink/linux/thread_datalink_driver.hpp"
#include "datalink/linux/udp_link.hpp"
#include "datalink/models/datalink_buffers.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/reliable_receiver_buffers.hpp"
#include "datalink/models/reliable_sender_buffers.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/node_id.hpp"
#include "datalink/types/node_id_text.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/linux/stdout_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "telemetry/linux/thread_telemetry_driver.hpp"
#include "telemetry/services/datalink_telemetry_uplink.hpp"
#include "telemetry/services/telemetry_config_receiver.hpp"
#include "telemetry/services/telemetry_manager.hpp"
#include "time/linux/steady_clock_driver.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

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
    /** @brief The places of the records of samples kept while the ground is not heard, or has not
     *         acknowledged them, as the flight controller */
    constexpr std::size_t TELEMETRY_SLOTS = 64;
    /** @brief The places of the records of descriptions kept the same way */
    constexpr std::size_t DESCRIPTION_SLOTS = 4;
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
     * @param time The time, for the origin of the cycles
     * @param groups The groups
     * @param stopping Set to stop
     */
    void publishCycles(const time::TimeManager &time,
                       CheckGroups &groups,
                       const std::atomic<bool> &stopping)
    {
        // A whole second: the periods of the rates fall on whole milliseconds of the cycles
        const time::TimePoint<time::LogicalClock> origin =
            std::chrono::floor<std::chrono::seconds>(time.now<time::LogicalClock>());
        const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
        for (std::uint32_t cycle = 0; !stopping.load(); ++cycle)
        {
            groups.publish(origin, cycle);
            std::this_thread::sleep_until(start + std::chrono::milliseconds{cycle + 1});
        }
    }

} // namespace

SimCheckResult runTelemetrySimCheck(std::uint16_t discoveryPort)
{
    // Before any thread is made: each one inherits the mask.
    const sigset_t stopSignals = blockStopSignals();

    // The managers in the order of their dependencies, each used once its init() succeeded
    // (CPP-21). Both clocks are real time.
    time::SteadyClockDriver systemClockDriver;
    time::SteadyClockDriver logicalClockDriver;
    time::TimeManager time{systemClockDriver, logicalClockDriver};
    if (!time.init())
    {
        // No logs yet: they read the time.
        std::cerr << PREFIX << "the time did not start\n";
        return SimCheckResult::NOT_STARTED;
    }
    time.setDisplayOffset(systemClockDriver.displayOffsetFromOs());

    diag::StdoutLogSink console;
    diag::DiagManager diag{time, console};
    if (!diag.init())
    {
        std::cerr << PREFIX << "the logs did not start\n";
        return SimCheckResult::NOT_STARTED;
    }

    // The data link, on the port of the discovery, where the ground is found by its beacons.
    datalink::ThreadDatalinkDriver driver;
    datalink::UdpLink link{diag, discoveryPort};
    const std::array<datalink::LinkConfig, 1> links{
        {{.link = &link, .timing = datalink::UDP_TIMING}}};
    datalink::DatalinkBuffers<1, NODES, NEIGHBOURS, IN_FLIGHT, RECEIVED> buffers;
    const datalink::NodeId id = datalink::drawRandomNumber();
    const auto start = static_cast<std::uint32_t>(datalink::drawRandomNumber());
    datalink::DatalinkManager datalink{
        time,
        diag,
        driver,
        links,
        {.id = id, .type = datalink::NodeType::FLIGHT_CONTROLLER, .start = start},
        buffers.storage()};
    if (!datalink.init())
    {
        diag.rootLogger().error() << PREFIX << "datalink did not start";
        return SimCheckResult::NOT_STARTED;
    }

    // The telemetry, as the flight controller, its groups those of the check. datalink is
    // stopped on a failure.
    datalink::ReliableSenderBuffers<1, TELEMETRY_SLOTS> sampleSlots;
    datalink::ReliableSenderBuffers<1, DESCRIPTION_SLOTS> descriptionSlots;
    DatalinkTelemetryUplink uplink{datalink, sampleSlots.storage(), descriptionSlots.storage()};
    ThreadTelemetryDriver telemetryDriver;
    TelemetryManager telemetry{time, diag, telemetryDriver, uplink, start, TELEMETRY_SLOTS};
    if (!telemetry.init())
    {
        datalink.stop();
        return SimCheckResult::NOT_STARTED;
    }
    // The groups are made before the configuration can come, which refuses a group made after.
    CheckGroups groups{telemetry.root()};
    datalink::ReliableReceiverBuffers<CONFIG_STREAMS> configStreams;
    const TelemetryConfigReceiver configReceiver{datalink,
                                                 telemetry,
                                                 diag,
                                                 configStreams.streams()};

    diag.rootLogger().info() << PREFIX << "started, identity " << datalink::NodeIdText{id}.text();

    // The threads of the clocks, of the data link and of telemetry do the work; one more
    // publishes the groups, until SIGINT or SIGTERM.
    std::atomic<bool> stopping{false};
    std::thread publisher;
    // std::thread throws when the OS cannot make a thread (CPP-5): logged, and what started stops
    try
    {
        publisher =
            std::thread{[&time, &groups, &stopping] { publishCycles(time, groups, stopping); }};
    }
    catch (const std::system_error &error)
    {
        diag.rootLogger().error() << PREFIX << "no thread to publish: " << error.what();
        telemetry.stop();
        datalink.stop();
        return SimCheckResult::NOT_STARTED;
    }
    int signal = 0;
    sigwait(&stopSignals, &signal);
    diag.rootLogger().info() << PREFIX << "stopping";
    stopping.store(true);
    publisher.join();
    // Nothing publishes any more: telemetry stops before the groups it holds go, and before
    // datalink.
    telemetry.stop();
    datalink.stop();
    return SimCheckResult::OK;
}

} // namespace quadrille::telemetry
