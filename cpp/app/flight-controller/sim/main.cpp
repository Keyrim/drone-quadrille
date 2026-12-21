// flight-controller, sim variant: the flight software on the laptop, the hardware played by
// Gazebo. Its logs go to its console, and to the backend through the reliable delivery.

#include "datalink/constants/link_timings.hpp"
#include "datalink/linux/random_number.hpp"
#include "datalink/linux/udp_link.hpp"
#include "datalink/models/datalink_buffers.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/reliable_sender_buffers.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "datalink/types/node_id_text.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/linux/stdout_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/ground_log_sink.hpp"
#include "sim/services/sim_manager.hpp"
#include "time/linux/display_offset_from_os.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/active_object.hpp>
#include <act_timer/timer_manager.hpp>

// The POSIX signals, which <csignal> does not declare.
#include <signal.h> // NOLINT(modernize-deprecated-headers,hicpp-deprecated-headers)

#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <iostream>
#include <system_error>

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
/** @brief Between two lines that tell the program runs, so that the backend has lines to
 *         receive when it comes back */
constexpr std::time_t HEARTBEAT_SECONDS = 1;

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
    // (CPP-21). The logical clock is the simulated time of Gazebo, the timers of sim; the system
    // clock stays real time. The timers of the system clock first: a thread that does not start is
    // the one exception of the laptop (CPP-5).
    act::timer::TimerManager timers;
    try
    {
        timers.start({.name = "timers"});
    }
    catch (const std::system_error &)
    {
        // No logs yet: they read the time.
        std::cerr << "flight-controller-sim: the thread of the timers did not start\n";
        return EXIT_FAILURE;
    }
    quadrille::sim::SimManager sim;
    if (!sim.init())
    {
        // sim logs nothing: it is made before the logs, which read its time.
        std::cerr << "flight-controller-sim: the clock of Gazebo was not read\n";
        return EXIT_FAILURE;
    }

    const quadrille::time::Clocks clocks{.system = timers, .logical = sim.logicalTimers()};
    quadrille::time::TimeManager time;
    if (!time.init())
    {
        return EXIT_FAILURE;
    }
    time.setDisplayOffset(quadrille::time::DisplayOffsetFromOs(timers));

    quadrille::diag::StdoutLogSink logSink;
    quadrille::diag::DiagManager diag{clocks, logSink};
    if (!diag.init())
    {
        // No logs: they are what did not start.
        std::cerr << "flight-controller-sim: the logs did not start\n";
        return EXIT_FAILURE;
    }

    // The data link: one link, on the port of the discovery, where the backend and the other
    // drones are found by their beacons: no address is known in advance. Its thread is made
    // before it, which posts to it.
    act::ao::ActiveObject<quadrille::datalink::DatalinkWakeUp,
                          quadrille::datalink::DatalinkManager::QUEUE_CAPACITY>
        thread;
    quadrille::datalink::UdpLink link{diag, QUADRILLE_DATALINK_PORT};
    const std::array<quadrille::datalink::LinkConfig, 1> links{
        {{.link = &link, .timing = quadrille::datalink::UDP_TIMING}}};
    quadrille::datalink::DatalinkBuffers<1, NODES, NEIGHBOURS, IN_FLIGHT, RECEIVED> buffers;
    const std::uint64_t id = quadrille::datalink::drawRandomNumber();
    quadrille::datalink::DatalinkManager datalink{
        clocks,
        time,
        diag,
        thread,
        links,
        {.id = id,
         .type = quadrille::datalink::NodeType::FLIGHT_CONTROLLER,
         .start = static_cast<std::uint32_t>(quadrille::datalink::drawRandomNumber())},
        buffers.storage()};
    // From here on, each way out stops the time of Gazebo first, then what started.
    if (!datalink.init())
    {
        sim.stop();
        return EXIT_FAILURE;
    }
    try
    {
        thread.start(datalink, {.name = "datalink"});
    }
    catch (const std::system_error &)
    {
        sim.stop();
        datalink.stop();
        diag.rootLogger().error() << "the thread of datalink did not start";
        return EXIT_FAILURE;
    }

    // The logs go to the backend too, kept until it acknowledges them. datalink and its thread
    // are stopped before the sink goes, and nothing logs once they are stopped.
    quadrille::datalink::ReliableSenderBuffers<1, KEPT_LINES> lines;
    quadrille::diag::GroundLogSink groundSink{clocks, datalink, lines.storage()};
    if (diag.addSink(groundSink) != quadrille::diag::DiagManager::AddSinkResult::OK)
    {
        sim.stop();
        datalink.stop();
        thread.stop();
        return EXIT_FAILURE;
    }
    diag.rootLogger().info() << "flight-controller-sim started, identity "
                             << quadrille::datalink::NodeIdText{id}.text();

    // The threads of the timers and of the data link do the work, until SIGINT or SIGTERM.
    const timespec heartbeat{.tv_sec = HEARTBEAT_SECONDS, .tv_nsec = 0};
    std::uint32_t beats = 0;
    while (sigtimedwait(&stopSignals, nullptr, &heartbeat) < 0)
    {
        if (errno == EAGAIN)
        {
            ++beats;
            diag.rootLogger().info() << "heartbeat " << beats;
        }
    }
    // The time of Gazebo first: no timer of the logical clock is called once the rest stops. Then
    // datalink, then its thread: a turn asked runs, on links stopped.
    sim.stop();
    datalink.stop();
    thread.stop();
    return EXIT_SUCCESS;
}
