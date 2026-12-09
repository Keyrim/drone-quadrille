// backend: the ground, on the laptop. It gathers the logs of every node in one file.

#include "datalink/constants/link_timings.hpp"
#include "datalink/linux/random_number.hpp"
#include "datalink/linux/thread_datalink_driver.hpp"
#include "datalink/linux/udp_link.hpp"
#include "datalink/models/datalink_buffers.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/reliable_receiver_buffers.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/node_id_text.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/linux/file_log_sink.hpp"
#include "diag/linux/stdout_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/ground_log_writer.hpp"
#include "diag/services/log_receiver.hpp"
#include "time/linux/steady_clock_driver.hpp"
#include "time/services/time_manager.hpp"

// The POSIX signals, which <csignal> does not declare.
#include <signal.h> // NOLINT(modernize-deprecated-headers,hicpp-deprecated-headers)

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <system_error>

namespace
{

constexpr std::size_t NODES = 128;      ///< The nodes heard at once
constexpr std::size_t NEIGHBOURS = 128; ///< The nodes that reach it straight
constexpr std::size_t IN_FLIGHT = 256;  ///< The DATA in flight, all its neighbours together
/** @brief The message types the nodes send through the reliable delivery: diag.LogLine */
constexpr std::size_t GROUND_MESSAGE_TYPES = 1;
/** @brief The streams of the reliable delivery received: one per node of the table and message
 *         type, as a stream is freed only when its node is forgotten from the table */
constexpr std::size_t GROUND_RECEIVERS = NODES * GROUND_MESSAGE_TYPES;
constexpr std::size_t RECEIVED = 64; ///< The blocks queued, for the backlog of the drones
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
    // (CPP-21). Both clocks are real time.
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

    // The data link: one link, bound to the port the drones send to.
    quadrille::datalink::ThreadDatalinkDriver driver;
    quadrille::datalink::UdpLink link{diag, QUADRILLE_DATALINK_PORT, std::nullopt};
    const std::array<quadrille::datalink::LinkConfig, 1> links{
        {{.link = &link, .timing = quadrille::datalink::UDP_TIMING}}};
    // GROUND_RECEIVERS grows with NODES and with each message type sent through the ground
    // delivery: the records of a stream with no place are dropped (receiversFull) until a node
    // forgotten from the table frees one.
    quadrille::datalink::
        DatalinkBuffers<1, NODES, NEIGHBOURS, IN_FLIGHT, GROUND_RECEIVERS, RECEIVED>
            buffers;
    quadrille::datalink::DatalinkManager datalink{
        time,
        diag,
        driver,
        links,
        {.id = id,
         .type = quadrille::datalink::NodeType::BACKEND,
         .start = static_cast<std::uint32_t>(quadrille::datalink::drawRandomNumber())},
        buffers.storage()};
    if (!datalink.init())
    {
        return EXIT_FAILURE;
    }
    // The lines of the nodes: each one acknowledged is in the file. One stream per node that may
    // send its lines; a stream is freed when its node is forgotten from the table. datalink is
    // stopped before the receiver goes.
    quadrille::datalink::ReliableReceiverBuffers<NODES> lineStreams;
    const quadrille::diag::LogReceiver receiver{datalink, writer, lineStreams.streams()};

    diag.rootLogger().info() << "backend started, identity "
                             << quadrille::datalink::NodeIdText{id}.text() << ", log file " << path;

    // The threads of the clocks and of the data link do the work, until SIGINT or SIGTERM.
    int signal = 0;
    sigwait(&stopSignals, &signal);
    diag.rootLogger().info() << "backend stopping";
    datalink.stop();
    return EXIT_SUCCESS;
}
