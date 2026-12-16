// flight-controller, sim variant: the flight software on the laptop, the hardware played by
// Gazebo. Its logs go to its console, and to the backend through the reliable delivery.

#include "datalink/constants/link_timings.hpp"
#include "datalink/linux/random_number.hpp"
#include "datalink/linux/thread_datalink_driver.hpp"
#include "datalink/linux/udp_link.hpp"
#include "datalink/models/datalink_buffers.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/reliable_receiver_buffers.hpp"
#include "datalink/models/reliable_sender_buffers.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/node_id_text.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/linux/stdout_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/ground_log_sink.hpp"
#include "sim/services/sim_manager.hpp"
#include "telemetry/linux/thread_telemetry_driver.hpp"
#include "telemetry/services/datalink_telemetry.hpp"
#include "telemetry/services/datalink_telemetry_uplink.hpp"
#include "telemetry/services/telemetry_config_receiver.hpp"
#include "telemetry/services/telemetry_manager.hpp"
#include "time/linux/steady_clock_driver.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

// The POSIX signals, which <csignal> does not declare.
#include <signal.h> // NOLINT(modernize-deprecated-headers,hicpp-deprecated-headers)

#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <ctime>

namespace
{

/** @brief The nodes heard at once: the backend, and the other simulated drones */
constexpr std::size_t NODES = 16;
/** @brief The places of its link: the backend, and up to 15 other simulated drones, which it
 *         hears and greets as it does the backend */
constexpr std::size_t NEIGHBOURS = 16;
constexpr std::size_t IN_FLIGHT = 32; ///< The DATA in flight to the backend: two windows
/** @brief The blocks queued: each beacon of a node of the laptop comes once per interface */
constexpr std::size_t RECEIVED = 64;
/** @brief The lines kept while the backend is not heard, or has not acknowledged them */
constexpr std::size_t KEPT_LINES = 256;
/** @brief The places of the records of samples kept while the backend is not heard, or has not
 *         acknowledged them */
constexpr std::size_t TELEMETRY_SLOTS = 64;
/** @brief The places of the records of descriptions kept the same way */
constexpr std::size_t DESCRIPTION_SLOTS = 4;
/** @brief The time between two publications of the counters of datalink, which is the time a
 *         signal is waited for */
constexpr long COUNTERS_PERIOD_MS = 100;
/** @brief The beats of the counters between two lines that tell the program runs, so that the
 *         backend has lines to receive when it comes back */
constexpr std::uint32_t BEATS_PER_HEARTBEAT = 10;
constexpr long MS_PER_SECOND = 1000;
constexpr long NS_PER_MS = 1000000;

/**
 * @brief Block SIGINT and SIGTERM in this thread, and in each thread it makes from now on, so
 *        that main() waits for them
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

} // namespace

int main()
{
    // Before any thread is made: each one inherits the mask.
    const sigset_t stopSignals = blockStopSignals();

    // The managers in the order of their dependencies, each used once its init() succeeded
    // (CPP-21). The logical clock is the simulated time of Gazebo; the system clock stays real
    // time.
    quadrille::sim::SimManager sim;
    if (!sim.init())
    {
        return EXIT_FAILURE;
    }

    quadrille::time::SteadyClockDriver systemClockDriver;
    quadrille::time::TimeManager time{systemClockDriver, sim.logicalClockDriver()};
    if (!time.init())
    {
        return EXIT_FAILURE;
    }
    time.setDisplayOffset(systemClockDriver.displayOffsetFromOs());

    quadrille::diag::StdoutLogSink logSink;
    quadrille::diag::DiagManager diag{time, logSink};
    if (!diag.init())
    {
        return EXIT_FAILURE;
    }

    // The data link: one link, on the port of the discovery, where the backend and the other
    // drones are found by their beacons: no address is known in advance.
    quadrille::datalink::ThreadDatalinkDriver driver;
    quadrille::datalink::UdpLink link{diag, QUADRILLE_DATALINK_PORT};
    const std::array<quadrille::datalink::LinkConfig, 1> links{
        {{.link = &link, .timing = quadrille::datalink::UDP_TIMING}}};
    quadrille::datalink::DatalinkBuffers<1, NODES, NEIGHBOURS, IN_FLIGHT, RECEIVED> buffers;
    const std::uint64_t id = quadrille::datalink::drawRandomNumber();
    const auto start = static_cast<std::uint32_t>(quadrille::datalink::drawRandomNumber());
    quadrille::datalink::DatalinkManager datalink{
        time,
        diag,
        driver,
        links,
        {.id = id, .type = quadrille::datalink::NodeType::FLIGHT_CONTROLLER, .start = start},
        buffers.storage()};
    if (!datalink.init())
    {
        return EXIT_FAILURE;
    }

    // The logs go to the backend too, kept until it acknowledges them. datalink is stopped
    // before the sink goes, and nothing logs once it is stopped.
    quadrille::datalink::ReliableSenderBuffers<1, KEPT_LINES> lines;
    quadrille::diag::GroundLogSink groundSink{time, datalink, lines.storage()};
    if (diag.addSink(groundSink) != quadrille::diag::DiagManager::AddSinkResult::OK)
    {
        datalink.stop();
        return EXIT_FAILURE;
    }

    // The telemetry: the records go to the backend through two senders, the descriptions apart
    // from the samples, and its configuration comes back through a receiver. Each is started once
    // the one before it succeeded (CPP-21); datalink is stopped on a failure.
    quadrille::datalink::ReliableSenderBuffers<1, TELEMETRY_SLOTS> sampleSlots;
    quadrille::datalink::ReliableSenderBuffers<1, DESCRIPTION_SLOTS> descriptionSlots;
    quadrille::telemetry::DatalinkTelemetryUplink uplink{datalink,
                                                         sampleSlots.storage(),
                                                         descriptionSlots.storage()};
    quadrille::telemetry::ThreadTelemetryDriver telemetryDriver;
    quadrille::telemetry::TelemetryManager telemetry{time,
                                                     diag,
                                                     telemetryDriver,
                                                     uplink,
                                                     start,
                                                     TELEMETRY_SLOTS};
    if (!telemetry.init())
    {
        datalink.stop();
        return EXIT_FAILURE;
    }
    // The groups are made before the configuration can come, which refuses a group made after.
    quadrille::telemetry::DatalinkTelemetry datalinkTelemetry{telemetry.root(), links.size()};
    quadrille::datalink::ReliableReceiverBuffers<NODES> configStreams;
    const quadrille::telemetry::TelemetryConfigReceiver configReceiver{datalink,
                                                                       telemetry,
                                                                       diag,
                                                                       configStreams.streams()};

    diag.rootLogger().info() << "flight-controller-sim started, identity "
                             << quadrille::datalink::NodeIdText{id}.text();

    // The threads of the clocks, of the data link and of telemetry do the work; this one
    // publishes the counters, until SIGINT or SIGTERM.
    const timespec period{.tv_sec = COUNTERS_PERIOD_MS / MS_PER_SECOND,
                          .tv_nsec = (COUNTERS_PERIOD_MS % MS_PER_SECOND) * NS_PER_MS};
    std::uint32_t beats = 0;
    while (sigtimedwait(&stopSignals, nullptr, &period) < 0)
    {
        if (errno == EAGAIN)
        {
            ++beats;
            datalinkTelemetry.publish(time.now<quadrille::time::LogicalClock>(),
                                      datalink.counters(),
                                      groundSink.counters(),
                                      uplink.samplesCounters());
            if (beats % BEATS_PER_HEARTBEAT == 0)
            {
                diag.rootLogger().info() << "heartbeat " << beats / BEATS_PER_HEARTBEAT;
            }
        }
    }
    // Nothing publishes any more: telemetry stops before the groups it holds go, and before
    // datalink.
    telemetry.stop();
    datalink.stop();
    return EXIT_SUCCESS;
}
