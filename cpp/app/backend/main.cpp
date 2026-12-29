// backend: the ground, on the laptop. It gathers the logs of every node in one file, and the
// telemetry of each drone in one CSV file per start; it sends the drones the rates of its YAML
// file.
//
// Usage: backend [<folder of the logs> [<YAML file of telemetry>]]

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
#include "datalink/types/node_id_text.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/linux/file_log_sink.hpp"
#include "diag/linux/stdout_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/ground_log_writer.hpp"
#include "diag/services/log_receiver.hpp"
#include "telemetry/linux/config_file_event.hpp"
#include "telemetry/linux/config_store_event.hpp"
#include "telemetry/linux/csv_writer_factory.hpp"
#include "telemetry/linux/telemetry_config_file.hpp"
#include "telemetry/linux/telemetry_config_store.hpp"
#include "telemetry/linux/telemetry_receiver.hpp"
#include "time/linux/display_offset_from_os.hpp"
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
constexpr const char *DEFAULT_TELEMETRY_FILE = "telemetry.yaml";
/** @brief The places of the sender of the configuration, per drone: 8 parts for a configuration
 *         of MAX_CONFIG_ENTRIES entries, and room for the one before it */
constexpr std::size_t CONFIG_SLOTS = 18;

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
    // (CPP-21). Both clocks are real time: the timers first, the one manager of the program, given
    // for both, and a thread that does not start is the one exception of the laptop (CPP-5).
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
    const quadrille::time::Clocks clocks{.system = timers, .logical = timers};
    quadrille::time::TimeManager time;
    if (!time.init())
    {
        return EXIT_FAILURE;
    }
    time.setDisplayOffset(quadrille::time::DisplayOffsetFromOs(timers));

    quadrille::diag::StdoutLogSink console;
    quadrille::diag::DiagManager diag{clocks, console};
    if (!diag.init())
    {
        return EXIT_FAILURE;
    }

    const std::uint64_t id = quadrille::datalink::drawRandomNumber();

    // The logs of every node, this one included, are written to one file of the folder. The console
    // shows those of this node only.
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
    quadrille::diag::GroundLogWriter writer{clocks, time, "backend", id, file};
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
        clocks,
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

    // The telemetry of the drones: the descriptions come through a receiver, one stream per node,
    // and the blocks of samples by the bulk lane; the configuration goes out through a sender with
    // CONFIG_SLOTS places per drone. datalink is stopped before any of them goes, and the file
    // and the store first, each with its thread, since they send. Each thread is made before its
    // handler, which posts to it.
    quadrille::datalink::ReliableReceiverBuffers<NODES> descriptionStreams;
    const std::array<quadrille::datalink::AbsBulkLink *, 1> bulkLinks{&link};
    quadrille::datalink::BulkBuffers<quadrille::datalink::MAX_BULK_SLOTS, NODES> sampleBlocks;
    quadrille::datalink::BulkLane samples{datalink,
                                          bulkLinks,
                                          sampleBlocks.storage(),
                                          quadrille::datalink::BULK_UDP_RETRY};
    quadrille::datalink::ReliableSenderBuffers<NODES, CONFIG_SLOTS> configSlots;
    act::ao::ActiveObject<quadrille::telemetry::ConfigStoreEvent,
                          quadrille::telemetry::TelemetryConfigStore::QUEUE_CAPACITY>
        storeThread;
    quadrille::telemetry::TelemetryConfigStore store{clocks,
                                                     datalink,
                                                     diag,
                                                     storeThread,
                                                     configSlots.storage()};
    try
    {
        storeThread.start(store, {.name = "config-store"});
    }
    catch (const std::system_error &)
    {
        datalink.stop();
        thread.stop();
        diag.rootLogger().error() << "the thread of the store of telemetry did not start";
        return EXIT_FAILURE;
    }
    quadrille::telemetry::CsvWriterFactory csvFactory{diag, folder};
    quadrille::telemetry::TelemetryReceiver telemetry{datalink,
                                                      samples,
                                                      diag,
                                                      csvFactory,
                                                      descriptionStreams.streams()};
    act::ao::ActiveObject<quadrille::telemetry::ConfigFileEvent,
                          quadrille::telemetry::TelemetryConfigFile::QUEUE_CAPACITY>
        fileThread;
    quadrille::telemetry::TelemetryConfigFile configFile{
        clocks,
        diag,
        fileThread,
        store,
        args.size() > 2 ? std::filesystem::path{args[2]}
                        : std::filesystem::path{DEFAULT_TELEMETRY_FILE}};
    configFile.start();
    try
    {
        fileThread.start(configFile, {.name = "config-file"});
    }
    catch (const std::system_error &)
    {
        store.stop();
        storeThread.stop();
        datalink.stop();
        thread.stop();
        diag.rootLogger().error() << "the thread of the file of telemetry did not start";
        return EXIT_FAILURE;
    }

    diag.rootLogger().info() << "backend started, identity "
                             << quadrille::datalink::NodeIdText{id}.text() << ", log file " << path;

    // The threads of the timers, of the data link, of the file and of the store do the work, until
    // SIGINT or SIGTERM.
    int signal = 0;
    sigwait(&stopSignals, &signal);
    diag.rootLogger().info() << "backend stopping";
    // The file and the store first, since they send, each then its thread, which drops the poll or
    // the retry of its timer stopped; then datalink, then its thread: a turn asked runs, on links
    // stopped; then the rows the receiver holds are written.
    configFile.stop();
    fileThread.stop();
    store.stop();
    storeThread.stop();
    datalink.stop();
    thread.stop();
    telemetry.flush();
    return EXIT_SUCCESS;
}
