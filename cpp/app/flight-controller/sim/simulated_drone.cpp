#include "simulated_drone.hpp"

#include "abs_sim_pilot.hpp"
#include "attitude/services/abs_attitude_filter.hpp"
#include "attitude/services/complementary_filter.hpp"
#include "attitude/services/kalman_filter.hpp"
#include "attitude/services/null_attitude_listener.hpp"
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
#include "diag/linux/stdout_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/ground_log_sink.hpp"
#include "diag/services/logger.hpp"
#include "flight_components.hpp"
#include "flying_filter.hpp"
#include "sim/constants/gazebo_model.hpp"
#include "sim/services/sim_manager.hpp"
#include "sim/types/link_state.hpp"
#include "sim/utilities/describe.hpp"
#include "telemetry/services/datalink_telemetry.hpp"
#include "telemetry/services/datalink_telemetry_uplink.hpp"
#include "telemetry/services/telemetry_config_receiver.hpp"
#include "telemetry/services/telemetry_manager.hpp"
#include "telemetry/types/telemetry_event.hpp"
#include "time/linux/display_offset_from_os.hpp"
#include "time/services/time_manager.hpp"
#include "time/types/clocks.hpp"

#include <act_ao/active_object.hpp>
#include <act_foundation/logger/logs_level.hpp>
#include <act_timer/timer_manager.hpp>

// The POSIX signals, which <csignal> does not declare.
#include <signal.h> // NOLINT(modernize-deprecated-headers,hicpp-deprecated-headers)

#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <ctime>
#include <iostream>
#include <memory>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

namespace quadrille
{

namespace
{

    constexpr std::string_view DRONE = "quad"; ///< The drone in the world of cpp/lib/sim/gazebo/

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
    /** @brief The blocks of samples kept while the backend is not heard, or has not acknowledged
     *         them */
    constexpr std::size_t TELEMETRY_BLOCKS = quadrille::datalink::MAX_BULK_SLOTS;
    /** @brief The places of the records of descriptions kept the same way */
    constexpr std::size_t DESCRIPTION_SLOTS = 4;
    /** @brief The time between two publications of the counters of datalink, which is the time a
     *         signal is waited for */
    constexpr long COUNTERS_PERIOD_MS = 100;
    /** @brief The beats of the counters between two lines, in debug, that tell the program runs */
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

    /** @brief How the drone ends, from the answer of its pilot that ends it */
    quadrille::RunResult resultOf(quadrille::AbsSimPilot::Look look)
    {
        return look == quadrille::AbsSimPilot::Look::OVER ? quadrille::RunResult::OK
                                                          : quadrille::RunResult::FAILED;
    }

} // namespace

RunResult runSimulatedDrone(std::string_view program,
                            FlyingFilter flying,
                            const PilotMaker &makePilot)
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
        std::cerr << program << ": the thread of the timers did not start\n";
        return RunResult::FAILED;
    }
    quadrille::sim::SimManager sim{
        {.drone = std::string{DRONE}, .maxRotorSpeed = quadrille::sim::MOST_ROTOR_SPEED}};
    if (!sim.init())
    {
        // sim logs nothing: it is made before the logs, which read its time.
        std::cerr << program << ": " << quadrille::sim::describe(sim.linkState()) << '\n';
        return RunResult::FAILED;
    }

    const quadrille::time::Clocks clocks{.system = timers, .logical = sim.logicalTimers()};
    quadrille::time::TimeManager time;
    if (!time.init())
    {
        return RunResult::FAILED;
    }
    time.setDisplayOffset(quadrille::time::DisplayOffsetFromOs(timers));

    quadrille::diag::StdoutLogSink logSink;
    quadrille::diag::DiagManager diag{clocks, logSink};
    if (!diag.init())
    {
        // No logs: they are what did not start.
        std::cerr << program << ": the logs did not start\n";
        return RunResult::FAILED;
    }
    // Its debug lines are for who works on it: set DEBG here to read them.
    diag.rootLogger().setLevel(act::foundation::LogsLevel::INFO);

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
    const auto start = static_cast<std::uint32_t>(quadrille::datalink::drawRandomNumber());
    quadrille::datalink::DatalinkManager datalink{
        clocks,
        time,
        diag,
        thread,
        links,
        {.id = id, .type = quadrille::datalink::NodeType::FLIGHT_CONTROLLER, .start = start},
        buffers.storage()};
    // Until telemetry runs, each way out stops the time of Gazebo first, then what started.
    if (!datalink.init())
    {
        sim.stop();
        return RunResult::FAILED;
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
        return RunResult::FAILED;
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
        return RunResult::FAILED;
    }

    // The telemetry: the samples go to the backend by the bulk lane, the descriptions through a
    // sender, and its configuration comes back through a receiver. Each is started once
    // the one before it succeeded (CPP-21); datalink and its thread are stopped on a failure. Its
    // thread is made before it, which posts to it.
    const std::array<quadrille::datalink::AbsBulkLink *, 1> bulkLinks{&link};
    quadrille::datalink::BulkBuffers<TELEMETRY_BLOCKS, 0> sampleBlocks;
    quadrille::datalink::BulkLane samples{datalink,
                                          bulkLinks,
                                          sampleBlocks.storage(),
                                          quadrille::datalink::BULK_UDP_RETRY};
    quadrille::datalink::ReliableSenderBuffers<1, DESCRIPTION_SLOTS> descriptionSlots;
    quadrille::telemetry::DatalinkTelemetryUplink uplink{datalink,
                                                         samples,
                                                         descriptionSlots.storage()};
    act::ao::ActiveObject<quadrille::telemetry::TelemetryEvent,
                          quadrille::telemetry::TelemetryManager::QUEUE_CAPACITY>
        telemetryThread;
    quadrille::telemetry::TelemetryManager telemetry{clocks,
                                                     diag,
                                                     telemetryThread,
                                                     uplink,
                                                     start,
                                                     TELEMETRY_BLOCKS};
    if (!telemetry.init())
    {
        sim.stop();
        datalink.stop();
        thread.stop();
        return RunResult::FAILED;
    }
    try
    {
        telemetryThread.start(telemetry, {.name = "telemetry"});
    }
    catch (const std::system_error &)
    {
        sim.stop();
        datalink.stop();
        thread.stop();
        diag.rootLogger().error() << "the thread of telemetry did not start";
        return RunResult::FAILED;
    }
    // The pilot, whose radio may be there or not. Before the components, whose rc starts its beat:
    // it outlives them, so stopProgram() ends the beat, which would call what they own.
    const std::unique_ptr<AbsSimPilot> pilot = makePilot(clocks, diag);

    // The way out from here on. telemetry first, then its thread, which handles what it accepted:
    // before the groups it reads go, those of sim in sim.stop(), and before datalink, which its
    // passes send through. The steps that still run publish to queues that nothing packs any more.
    // Then the time of Gazebo: no step runs once sim.stop() returned, so no timer of the logical
    // clock is called, no sensor gives anything and the managers of the components handle no more
    // event. Then the beat of the radio, on the clock of the pilot: nothing calls rc once
    // pilot->stop() returned. A step deadline or a retry of imu or baro, or the loss of the radio,
    // on the system clock, may still post to their queues, which nothing empties any more. Then
    // datalink, then its thread: a turn asked runs, on links stopped.
    const auto stopProgram = [&]() {
        telemetry.stop();
        telemetryThread.stop();
        sim.stop();
        pilot->stop();
        datalink.stop();
        thread.stop();
    };

    // The groups are made before the configuration can come, which refuses a group made after.
    // What holds them is declared after telemetry: they go before its tree.
    quadrille::telemetry::DatalinkTelemetry datalinkTelemetry{telemetry.root(), links.size()};
    // Nothing listens to the attitude: flight asks for the last one, and telemetry publishes it.
    quadrille::attitude::NullAttitudeListener attitudeListener;
    // One filter flies; the other one is observed, to compare them on the same flight.
    quadrille::attitude::ComplementaryFilter simple;
    quadrille::attitude::KalmanFilter kalman;
    quadrille::attitude::AbsAttitudeFilter *filter = &simple;
    quadrille::attitude::AbsAttitudeFilter *observed = &kalman;
    if (flying == FlyingFilter::KALMAN)
    {
        std::swap(filter, observed);
    }
    diag.rootLogger().info() << (flying == FlyingFilter::KALMAN
                                     ? "the Kalman filter flies, the simple one is observed"
                                     : "the simple filter flies, the Kalman one is observed");
    quadrille::FlightComponents components{clocks,
                                           diag,
                                           sim,
                                           sim.escBackend(),
                                           pilot->radio(),
                                           *filter,
                                           attitudeListener,
                                           observed};
    if (components.start(telemetry.root()) != quadrille::FlightComponents::StartResult::OK)
    {
        stopProgram();
        return RunResult::FAILED;
    }
    // After the components, so that their columns in the CSV files come before those of sim.
    sim.startTelemetry(telemetry.root());
    quadrille::datalink::ReliableReceiverBuffers<NODES> configStreams;
    const quadrille::telemetry::TelemetryConfigReceiver configReceiver{datalink,
                                                                       telemetry,
                                                                       diag,
                                                                       configStreams.streams()};
    // Last, once everything is made.
    components.startSteps();

    diag.rootLogger().info() << program << " started, identity "
                             << quadrille::datalink::NodeIdText{id}.text();

    // The threads of the timers, of the data link and of telemetry do the work, and that of sim
    // runs the steps, rc, imu, baro and attitude in them; this one publishes the counters, until
    // SIGINT or SIGTERM, until the link with Gazebo ends, or until the pilot says so.
    const timespec period{.tv_sec = COUNTERS_PERIOD_MS / MS_PER_SECOND,
                          .tv_nsec = (COUNTERS_PERIOD_MS % MS_PER_SECOND) * NS_PER_MS};
    std::uint32_t beats = 0;
    RunResult result = RunResult::INTERRUPTED;
    while (sigtimedwait(&stopSignals, nullptr, &period) < 0)
    {
        if (errno == EAGAIN)
        {
            ++beats;
            datalinkTelemetry.publish(clocks.logical.now(),
                                      datalink.counters(),
                                      groundSink.counters(),
                                      samples.counters());
            if (beats % BEATS_PER_HEARTBEAT == 0)
            {
                diag.rootLogger().debug() << "heartbeat " << beats / BEATS_PER_HEARTBEAT;
            }
            const quadrille::sim::LinkState gazebo = sim.linkState();
            if (gazebo != quadrille::sim::LinkState::JOINED)
            {
                diag.rootLogger().error() << quadrille::sim::describe(gazebo);
                result = RunResult::FAILED;
                break;
            }
            const AbsSimPilot::Look look = pilot->look(telemetry.stats().config != 0);
            if (look != AbsSimPilot::Look::GOES_ON)
            {
                result = resultOf(look);
                break;
            }
        }
    }
    stopProgram();
    return result;
}

} // namespace quadrille
