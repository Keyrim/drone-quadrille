// backend: the ground, on the laptop. It gathers the logs of every node in one file.

#include "datalink/constants/link_timings.hpp"
#include "datalink/linux/random_number.hpp"
#include "datalink/linux/udp_link.hpp"
#include "datalink/models/datalink_buffers.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/reliable_receiver_buffers.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "datalink/types/node_id_text.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/linux/file_log_sink.hpp"
#include "diag/linux/stdout_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/ground_log_writer.hpp"
#include "diag/services/log_receiver.hpp"
#include "time/linux/steady_clock_driver.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/active_object.hpp>
#include <act_timer/timer_manager.hpp>

// The POSIX signals, which <csignal> does not declare.
#include <signal.h> // NOLINT(modernize-deprecated-headers,hicpp-deprecated-headers)

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <iostream>
#include <span>
#include <string>
#include <system_error>

namespace
{

constexpr std::size_t NODES = 128; ///< The nodes heard at once
/** @brief The places of its link: one per drone it serves, each found by its beacon */
constexpr std::size_t NEIGHBOURS = 128;
constexpr std::size_t IN_FLIGHT = 256; ///< The DATA in flight, all its neighbours together
constexpr std::size_t RECEIVED = 64;   ///< The blocks queued, for the backlog of the drones
constexpr const char *DEFAULT_LOG_FOLDER = "logs";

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

int main(int argc, char **argv)
{
    // Before any thread is made: each one inherits the mask.
    const sigset_t stopSignals = blockStopSignals();

    // The managers in the order of their dependencies, each used once its init() succeeded
    // (CPP-21). Both clocks are real time. The timers first, the one clock of datalink, for both
    // uses: a thread that does not start is the one exception of the laptop (CPP-5).
    act::timer::TimerManager timers;
    try
    {
        timers.start({.name = "timers"});
    }
    catch (const std::system_error &)
    {
        // No logs yet: they read the time.
        std::cerr << "backend: the thread of the timers did not start\n";
        return EXIT_FAILURE;
    }
    quadrille::time::SteadyClockDriver systemClockDriver;
    quadrille::time::SteadyClockDriver logicalClockDriver;
    quadrille::time::TimeManager time{systemClockDriver, logicalClockDriver};
    if (!time.init())
    {
        return EXIT_FAILURE;
    }
    time.setDisplayOffset(systemClockDriver.displayOffsetFromOs());

    quadrille::diag::StdoutLogSink console;
    quadrille::diag::DiagManager diag{time, console};
    if (!diag.init())
    {
        return EXIT_FAILURE;
    }

    const std::uint64_t id = quadrille::datalink::drawRandomNumber();

    // The logs of every node, this one included, are written to one file of the folder.
    const std::span<char *> args{argv, static_cast<std::size_t>(argc)};
    const std::filesystem::path folder{args.size() > 1 ? args[1] : DEFAULT_LOG_FOLDER};
    std::error_code error;
    std::filesystem::create_directories(folder, error);
    if (error)
    {
        diag.rootLogger().error() << "cannot make the folder of the logs: " << error.message();
        return EXIT_FAILURE;
    }
    const std::string path =
        (folder /
         ("backend-" + std::to_string(static_cast<long long>(std::time(nullptr))) + ".log"))
            .string();
    quadrille::diag::FileLogSink file{path};
    if (file.start() != quadrille::diag::AbsLogSink::StartResult::OK)
    {
        diag.rootLogger().error() << "cannot open the log file " << path;
        return EXIT_FAILURE;
    }
    quadrille::diag::GroundLogWriter writer{time, "backend", id, file, console};
    if (diag.addSink(writer) != quadrille::diag::DiagManager::AddSinkResult::OK)
    {
        return EXIT_FAILURE;
    }

    // The data link: one link, on the port of the discovery, where the drones and the backend
    // find each other by their beacons. Its thread is made before it, which posts to it.
    act::ao::ActiveObject<quadrille::datalink::DatalinkWakeUp,
                          quadrille::datalink::DatalinkManager::QUEUE_CAPACITY>
        thread;
    quadrille::datalink::UdpLink link{diag, QUADRILLE_DATALINK_PORT};
    const std::array<quadrille::datalink::LinkConfig, 1> links{
        {{.link = &link, .timing = quadrille::datalink::UDP_TIMING}}};
    quadrille::datalink::DatalinkBuffers<1, NODES, NEIGHBOURS, IN_FLIGHT, RECEIVED> buffers;
    quadrille::datalink::DatalinkManager datalink{
        quadrille::time::Clocks{.system = timers, .logical = timers},
        time,
        diag,
        thread,
        links,
        {.id = id,
         .type = quadrille::datalink::NodeType::BACKEND,
         .start = static_cast<std::uint32_t>(quadrille::datalink::drawRandomNumber())},
        buffers.storage()};
    if (!datalink.init())
    {
        return EXIT_FAILURE;
    }
    try
    {
        thread.start(datalink, {.name = "datalink"});
    }
    catch (const std::system_error &)
    {
        datalink.stop();
        diag.rootLogger().error() << "the thread of datalink did not start";
        return EXIT_FAILURE;
    }
    // The lines of the nodes: each one acknowledged is in the file. One stream per node that may
    // send its lines; a stream is freed when its node is forgotten from the table. datalink is
    // stopped before the receiver goes.
    quadrille::datalink::ReliableReceiverBuffers<NODES> lineStreams;
    const quadrille::diag::LogReceiver receiver{datalink, writer, lineStreams.streams()};

    diag.rootLogger().info() << "backend started, identity "
                             << quadrille::datalink::NodeIdText{id}.text() << ", log file " << path;

    // The threads of the timers and of the data link do the work, until SIGINT or SIGTERM.
    int signal = 0;
    sigwait(&stopSignals, &signal);
    diag.rootLogger().info() << "backend stopping";
    // datalink, then its thread: a turn asked runs, on links stopped.
    datalink.stop();
    thread.stop();
    return EXIT_SUCCESS;
}
