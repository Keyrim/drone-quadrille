// flight-controller, sim variant: the flight software on the laptop, the hardware played by
// Gazebo. Its logs go to its console, and to the backend through the reliable delivery, and so does
// its telemetry. imu, baro and attitude run in the steps of the simulation: imu reads the simulated
// IMU and compass, baro the simulated barometer, attitude takes the samples of imu; each publishes
// to telemetry. At each sample, attitude gives four thrusts to motor, which keeps the motors cut,
// as nothing releases them yet: esc sends Gazebo stops only, and no motor turns. It runs until
// SIGINT or SIGTERM, and ends too when a simulated sensor gave nothing in the first second of
// simulated time.

#include "attitude/services/attitude_manager.hpp"
#include "attitude/services/null_attitude_listener.hpp"
#include "attitude/types/attitude_event.hpp"
#include "baro/services/baro_manager.hpp"
#include "baro/services/null_baro_listener.hpp"
#include "baro/types/baro_event.hpp"
#include "datalink/constants/link_timings.hpp"
#include "datalink/linux/random_number.hpp"
#include "datalink/linux/udp_link.hpp"
#include "datalink/models/datalink_buffers.hpp"
#include "datalink/models/link_config.hpp"
#include "datalink/models/reliable_receiver_buffers.hpp"
#include "datalink/models/reliable_sender_buffers.hpp"
#include "datalink/services/datalink_manager.hpp"
#include "datalink/types/datalink_wake_up.hpp"
#include "datalink/types/node_id_text.hpp"
#include "datalink/types/node_type.hpp"
#include "diag/linux/stdout_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/ground_log_sink.hpp"
#include "diag/services/logger.hpp"
#include "esc/services/esc_manager.hpp"
#include "imu/models/imu_config.hpp"
#include "imu/services/imu_manager.hpp"
#include "imu/types/imu_event.hpp"
#include "motor/models/motor_config.hpp"
#include "motor/services/motor_manager.hpp"
#include "sim/services/sim_manager.hpp"
#include "sim/services/step_active_object.hpp"
#include "sim/utilities/sensor_topics_of.hpp"
#include "sim/utilities/sim_motors_of.hpp"
#include "telemetry/services/datalink_telemetry.hpp"
#include "telemetry/services/datalink_telemetry_uplink.hpp"
#include "telemetry/services/telemetry_config_receiver.hpp"
#include "telemetry/services/telemetry_manager.hpp"
#include "telemetry/services/telemetry_node.hpp"
#include "telemetry/types/telemetry_event.hpp"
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
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

namespace
{

constexpr std::string_view WORLD = "flight"; ///< The world of cpp/lib/sim/gazebo/
constexpr std::string_view DRONE = "quad";   ///< The drone in it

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

/**
 * @brief The components of the simulated drone: esc and motor, which turn its motors, then imu,
 *        baro and attitude, which take its sensors, with their objects, which the steps of the
 *        simulation run
 * @note It must be destroyed before the tree of telemetry, where its managers hold groups, and only
 *       once SimManager::stop() returned.
 */
class FlightComponents
{
  public:
    /** @brief What start() answers */
    enum class StartResult : std::uint8_t
    {
        OK,          ///< The five managers and the three objects are started
        NO_ESC,      ///< esc did not start: neither did motor, attitude, imu and baro
        NO_MOTOR,    ///< motor did not start: neither did attitude, imu and baro
        NO_ATTITUDE, ///< attitude did not start: neither did imu and baro
        NO_IMU,      ///< imu did not start: neither did baro
        NO_BARO,     ///< baro did not start
    };

    /**
     * @brief Constructor
     * @param clocks The timer managers; must outlive the components
     * @param diag The logs; must outlive the components
     * @param sim The simulated sensors, motors and steps; must outlive the components
     */
    FlightComponents(quadrille::time::Clocks clocks,
                     quadrille::diag::DiagManager &diag,
                     quadrille::sim::SimManager &sim)
        : m_clocks(clocks),
          m_diag(diag),
          m_sim(sim)
    {
    }

    /**
     * @brief Start esc, then motor, which have no object, then attitude, then its object, then
     *        imu and baro the same way, each once the one before succeeded (CPP-21): the order of
     *        the board, so that the columns of the CSV files come in the same one
     * @note Called once. A sensor that gives nothing is no failure: SimManager::silentTopics()
     *       tells it.
     * @param parent The node of telemetry that attitude, imu and baro make their nodes under,
     *        before the first configuration of telemetry is applied
     * @return OK, or the first step that failed, its reason logged
     */
    [[nodiscard]] StartResult start(quadrille::telemetry::TelemetryNode &parent)
    {
        const quadrille::diag::Logger &logger = m_diag.rootLogger();

        quadrille::esc::EscManager &esc = m_esc.emplace(m_diag, m_sim.escBackend());
        if (!esc.init())
        {
            logger.error() << "esc did not start: no esc, no motor, no attitude, no sensor";
            return StartResult::NO_ESC;
        }
        // The settings by default are those of the drone of Gazebo: its rotors are in the order of
        // the places, and a command is a speed.
        quadrille::motor::MotorManager &motor =
            m_motor.emplace(m_diag, esc, quadrille::motor::MotorConfig{});
        if (!motor.init())
        {
            logger.error() << "motor did not start: no motor, no attitude, no sensor";
            return StartResult::NO_MOTOR;
        }

        // attitude before imu, whose listener it is.
        quadrille::attitude::AttitudeManager &attitude = m_attitude.emplace(m_clocks,
                                                                            m_diag,
                                                                            parent,
                                                                            motor,
                                                                            m_attitudeEvents,
                                                                            m_attitudeListener);
        if (!attitude.init())
        {
            logger.error() << "attitude did not start: no attitude, no sensor";
            return StartResult::NO_ATTITUDE;
        }
        m_attitudeEvents.start(attitude);

        // Neutral: Gazebo gives the measures in the axes of the drone, and their bias is what a
        // calibration leaves.
        quadrille::imu::ImuManager &imu = m_imu.emplace(m_clocks,
                                                        m_diag,
                                                        parent,
                                                        m_imuEvents,
                                                        m_sim.imuBackend(),
                                                        attitude,
                                                        quadrille::imu::ImuConfig{});
        if (!imu.init())
        {
            logger.error() << "imu did not start: no imu, no baro";
            return StartResult::NO_IMU;
        }
        m_imuEvents.start(imu);

        quadrille::baro::BaroManager &baro = m_baro.emplace(m_clocks,
                                                            m_diag,
                                                            parent,
                                                            m_baroEvents,
                                                            m_sim.baroBackend(),
                                                            m_baroListener);
        if (!baro.init())
        {
            logger.error() << "baro did not start";
            return StartResult::NO_BARO;
        }
        m_baroEvents.start(baro);
        return StartResult::OK;
    }

    /** @brief Start the steps of the simulation, which run the three objects from now on; called
     *         once, when start() answered OK */
    void startSteps()
    {
        m_sim.startSteps({m_imuEvents, m_baroEvents, m_attitudeEvents});
    }

  private:
    quadrille::time::Clocks m_clocks;
    quadrille::diag::DiagManager &m_diag;
    quadrille::sim::SimManager &m_sim;

    // The queues before the managers, which post to them until they are destroyed.
    quadrille::sim::StepActiveObject<quadrille::imu::ImuEvent,
                                     quadrille::imu::ImuManager::QUEUE_CAPACITY>
        m_imuEvents;
    quadrille::sim::StepActiveObject<quadrille::baro::BaroEvent,
                                     quadrille::baro::BaroManager::QUEUE_CAPACITY>
        m_baroEvents;
    quadrille::sim::StepActiveObject<quadrille::attitude::AttitudeEvent,
                                     quadrille::attitude::AttitudeManager::QUEUE_CAPACITY>
        m_attitudeEvents;

    // Nothing takes the attitude nor the pressure yet: they are published only.
    quadrille::attitude::NullAttitudeListener m_attitudeListener;
    quadrille::baro::NullBaroListener m_baroListener;

    // Made by start(), each once what it is given started.
    std::optional<quadrille::esc::EscManager> m_esc;
    std::optional<quadrille::motor::MotorManager> m_motor;
    std::optional<quadrille::attitude::AttitudeManager> m_attitude;
    std::optional<quadrille::imu::ImuManager> m_imu;
    std::optional<quadrille::baro::BaroManager> m_baro;
};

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
    quadrille::sim::SimManager sim{{.sensors = quadrille::sim::sensorTopicsOf(WORLD, DRONE),
                                    .motors = quadrille::sim::simMotorsOf(DRONE)}};
    if (!sim.init())
    {
        // sim logs nothing: it is made before the logs, which read its time.
        std::cerr << "flight-controller-sim: no time came from Gazebo, or gz-transport refused a "
                     "topic; start Gazebo first, with scripts/gazebo.sh\n";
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
    const auto start = static_cast<std::uint32_t>(quadrille::datalink::drawRandomNumber());
    quadrille::datalink::DatalinkManager datalink{
        clocks,
        time,
        diag,
        thread,
        links,
        {.id = id, .type = quadrille::datalink::NodeType::FLIGHT_CONTROLLER, .start = start},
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

    // The telemetry: the records go to the backend through two senders, the descriptions apart
    // from the samples, and its configuration comes back through a receiver. Each is started once
    // the one before it succeeded (CPP-21); datalink and its thread are stopped on a failure. Its
    // thread is made before it, which posts to it.
    quadrille::datalink::ReliableSenderBuffers<1, TELEMETRY_SLOTS> sampleSlots;
    quadrille::datalink::ReliableSenderBuffers<1, DESCRIPTION_SLOTS> descriptionSlots;
    quadrille::telemetry::DatalinkTelemetryUplink uplink{datalink,
                                                         sampleSlots.storage(),
                                                         descriptionSlots.storage()};
    act::ao::ActiveObject<quadrille::telemetry::TelemetryEvent,
                          quadrille::telemetry::TelemetryManager::QUEUE_CAPACITY>
        telemetryThread;
    quadrille::telemetry::TelemetryManager telemetry{clocks,
                                                     diag,
                                                     telemetryThread,
                                                     uplink,
                                                     start,
                                                     TELEMETRY_SLOTS};
    if (!telemetry.init())
    {
        sim.stop();
        datalink.stop();
        thread.stop();
        return EXIT_FAILURE;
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
        return EXIT_FAILURE;
    }
    // The way out from here on. The time of Gazebo first: no step runs once sim.stop() returned,
    // so no timer of the logical clock is called, no sensor gives anything and the managers of the
    // components handle no more event. A step deadline or a retry of imu or baro, on the system
    // clock, may still post to their queues, which nothing empties any more. Nothing publishes
    // then: telemetry, then its thread, which handles what it accepted, before the groups it holds
    // go, and before datalink, which its passes send through. Then datalink, then its thread: a
    // turn asked runs, on links stopped.
    const auto stopProgram = [&]() {
        sim.stop();
        telemetry.stop();
        telemetryThread.stop();
        datalink.stop();
        thread.stop();
    };

    // The groups are made before the configuration can come, which refuses a group made after.
    // What holds them is declared after telemetry: they go before its tree.
    quadrille::telemetry::DatalinkTelemetry datalinkTelemetry{telemetry.root(), links.size()};
    FlightComponents components{clocks, diag, sim};
    if (components.start(telemetry.root()) != FlightComponents::StartResult::OK)
    {
        stopProgram();
        return EXIT_FAILURE;
    }
    quadrille::datalink::ReliableReceiverBuffers<NODES> configStreams;
    const quadrille::telemetry::TelemetryConfigReceiver configReceiver{datalink,
                                                                       telemetry,
                                                                       diag,
                                                                       configStreams.streams()};
    // Last, once everything is made.
    components.startSteps();

    diag.rootLogger().info() << "flight-controller-sim started, identity "
                             << quadrille::datalink::NodeIdText{id}.text();

    // The threads of the timers, of the data link and of telemetry do the work, and that of
    // gz-transport runs the steps, imu, baro and attitude in them; this one publishes the counters,
    // until SIGINT or SIGTERM, or until a sensor is found to have given nothing in the first second
    // of simulated time; one that stops later does not end the program.
    const timespec period{.tv_sec = COUNTERS_PERIOD_MS / MS_PER_SECOND,
                          .tv_nsec = (COUNTERS_PERIOD_MS % MS_PER_SECOND) * NS_PER_MS};
    std::uint32_t beats = 0;
    int status = EXIT_SUCCESS;
    while (sigtimedwait(&stopSignals, nullptr, &period) < 0)
    {
        if (errno == EAGAIN)
        {
            ++beats;
            datalinkTelemetry.publish(clocks.logical.now(),
                                      datalink.counters(),
                                      groundSink.counters(),
                                      uplink.samplesCounters());
            if (beats % BEATS_PER_HEARTBEAT == 0)
            {
                diag.rootLogger().info() << "heartbeat " << beats / BEATS_PER_HEARTBEAT;
            }
            const std::vector<std::string> silent = sim.silentTopics();
            if (!silent.empty())
            {
                for (const std::string &topic : silent)
                {
                    diag.rootLogger().error()
                        << "nothing came on " << topic
                        << ": is the drone in the world? Else start both again";
                }
                status = EXIT_FAILURE;
                break;
            }
        }
    }
    stopProgram();
    return status;
}
