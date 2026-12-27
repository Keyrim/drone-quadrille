// attitude-sim-check: the attitude of the simulated drone, estimated from its sensors with the code
// of the board, against the exact one, which this program reads from the topic of the poses of
// Gazebo. sim, esc, motor, imu, baro and attitude are put together as in the flight controller; the
// steps of the simulation run them all. Nothing releases the motors: only stops are sent. Every 100
// samples, it logs the roll, the pitch and the heading, estimated then exact, and the gaps of the
// tilt and of the heading; every 1000, the counts since the last such lines and the largest gaps.
// It runs until SIGINT or SIGTERM, Gazebo started before it with scripts/gazebo.sh
// (docs/process/tests.md). Not beside a program that flies the drone: Gazebo takes one at a time.
//
// Usage: attitude-sim-check

#include "attitude/models/angles.hpp"
#include "attitude/models/attitude_data.hpp"
#include "attitude/services/abs_attitude_listener.hpp"
#include "attitude/services/attitude_manager.hpp"
#include "attitude/services/complementary_filter.hpp"
#include "attitude/types/attitude_event.hpp"
#include "attitude/types/attitude_state.hpp"
#include "attitude/utilities/angles_of.hpp"
#include "attitude_comparison.hpp"
#include "baro/models/baro_data.hpp"
#include "baro/services/abs_baro_listener.hpp"
#include "baro/services/baro_manager.hpp"
#include "baro/types/baro_event.hpp"
#include "diag/linux/stdout_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "esc/services/esc_manager.hpp"
#include "imu/models/compass_data.hpp"
#include "imu/models/imu_config.hpp"
#include "imu/models/imu_data.hpp"
#include "imu/services/abs_imu_listener.hpp"
#include "imu/services/imu_manager.hpp"
#include "imu/types/imu_event.hpp"
#include "motor/models/motor_config.hpp"
#include "motor/services/motor_manager.hpp"
#include "silent_telemetry.hpp"
#include "sim/constants/gazebo_model.hpp"
#include "sim/services/sim_manager.hpp"
#include "sim/services/step_active_object.hpp"
#include "sim/types/link_state.hpp"
#include "sim/utilities/describe.hpp"
#include "time/types/clocks.hpp"
#include "time_of.hpp"

#include <act_timer/timer_manager.hpp>

#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>

// The POSIX signals, which <csignal> does not declare.
#include <signal.h> // NOLINT(modernize-deprecated-headers,hicpp-deprecated-headers)

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <exception>
#include <iostream>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>

namespace
{

using quadrille::attitude::Angles;
using quadrille::attitude::AttitudeComparison;
using quadrille::attitude::AttitudeData;
using quadrille::attitude::AttitudeGap;
using quadrille::attitude::AttitudeManager;
using quadrille::attitude::AttitudeState;
using quadrille::imu::ImuManager;
using quadrille::sim::LinkState;
using quadrille::sim::SimManager;

constexpr std::string_view DRONE = "quad"; ///< The drone in the world of cpp/lib/sim/gazebo/

/** @brief The topic of the exact poses of what moves in the world, the drone and its parts */
constexpr std::string_view POSES_TOPIC = "/world/flight/dynamic_pose/info";

constexpr std::uint32_t ATTITUDE_EVERY = 100; ///< The samples between two lines of the attitude
constexpr std::uint32_t COUNTS_EVERY = 1000;  ///< The samples between two lines of the counts

/** @brief The time between two looks at the link with Gazebo and at the exact attitudes */
constexpr timespec LOOK_PERIOD{.tv_sec = 0, .tv_nsec = 100'000'000};

/** @brief The counts of a line, each since the start */
struct Counts
{
    std::uint32_t samples{0};     ///< The samples with values that imu told
    std::uint32_t missed{0};      ///< Those imu missed
    std::uint32_t writtenOver{0}; ///< Those written over in attitude
    std::uint32_t missing{0};     ///< Those that never came from Gazebo
    std::uint32_t backups{0};     ///< The turns of the backup
    std::uint32_t pressures{0};   ///< The pressures that baro told
    std::uint32_t poses{0};       ///< The exact attitudes that came
    std::uint32_t compared{0};    ///< Those compared with the estimated one of their time
    std::uint32_t unmatched{0};   ///< Those with no estimated one of their time
};

/**
 * @brief What the check does with what it is told: passes the measures of imu on to the attitude,
 *        compares each attitude with the exact one, and logs
 * @note The managers call it in the step of the simulation, and the topic of the poses in the
 *       thread of gz-transport: a mutex keeps the two apart.
 */
class AttitudeCheck final : public quadrille::imu::AbsImuListener,
                            public quadrille::baro::AbsBaroListener,
                            public quadrille::attitude::AbsAttitudeListener
{
  public:
    /**
     * @brief Constructor
     * @param diag The logs; must outlive the check
     * @param sim What counts the samples that never came; must outlive the check
     */
    AttitudeCheck(quadrille::diag::DiagManager &diag, const SimManager &sim)
        : m_logger(diag.rootLogger().createSubLogger("attitude-check")),
          m_sim(sim)
    {
    }

    /**
     * @brief Give the managers whose measures are passed on, and whose counts are read; set once,
     *        before the steps start
     * @note A setter, not parameters of the constructor: the managers are made with this listener.
     */
    void setManagers(AttitudeManager &attitude, const ImuManager &imu)
    {
        m_attitude = &attitude;
        m_imu = &imu;
    }

    void onImuData(const quadrille::imu::ImuData &data) override
    {
        m_attitude->onImuData(data);
        if (!data.measures.angularRate.has_value())
        {
            return;
        }
        const std::scoped_lock guard{m_mutex};
        ++m_counts.samples;
        // The attitude of this sample comes later in the step: the lines show the one before.
        if (m_counts.samples % ATTITUDE_EVERY == 0)
        {
            logAttitude();
        }
        if (m_counts.samples % COUNTS_EVERY == 0)
        {
            logCounts();
        }
    }

    void onCompassData(const quadrille::imu::CompassData &data) override
    {
        m_attitude->onCompassData(data);
    }

    void onBaroData(const quadrille::baro::BaroData &data) override
    {
        if (data.measures.pressure.has_value())
        {
            const std::scoped_lock guard{m_mutex};
            ++m_counts.pressures;
            m_pressure = *data.measures.pressure;
        }
    }

    void onAttitude(const AttitudeData &data) override
    {
        const std::scoped_lock guard{m_mutex};
        m_last = data;
        if (data.orientation.has_value())
        {
            keep(m_comparison.addEstimated(data.time, *data.orientation));
        }
    }

    /** @brief Take the exact poses of the world, that of the drone among them */
    void onPoses(const gz::msgs::Pose_V &poses)
    {
        for (const gz::msgs::Pose &pose : poses.pose())
        {
            if (pose.name() == DRONE)
            {
                const gz::msgs::Quaternion &exact = pose.orientation();
                const std::scoped_lock guard{m_mutex};
                ++m_counts.poses;
                keep(m_comparison.addExact(quadrille::sim::timeOf(poses.header().stamp()),
                                           {.w = static_cast<float>(exact.w()),
                                            .x = static_cast<float>(exact.x()),
                                            .y = static_cast<float>(exact.y()),
                                            .z = static_cast<float>(exact.z())}));
                return;
            }
        }
    }

    /**
     * @brief Get whether no exact attitude came while the IMU gave COUNTS_EVERY samples: the topic
     *        was never found, or the drone is not in its poses, and nothing is compared
     * @note From any thread.
     */
    [[nodiscard]] bool isWithoutPoses()
    {
        const std::scoped_lock guard{m_mutex};
        return m_counts.poses == 0 && m_counts.samples >= COUNTS_EVERY;
    }

  private:
    /** @brief Keep a gap, if there is one, for the next lines */
    void keep(const std::optional<AttitudeGap> &gap)
    {
        if (gap.has_value())
        {
            m_gap = gap;
            ++m_counts.compared;
            m_largestTilt = std::max(m_largestTilt, gap->tilt);
            m_largestHeading = std::max(m_largestHeading, std::fabs(gap->heading));
        }
    }

    /** @brief Log the last orientation compared since the last such line, or the state when there
     *         is none. What the heading follows is logged by attitude, when it changes. */
    void logAttitude()
    {
        if (m_last.state != AttitudeState::READY || !m_gap.has_value())
        {
            m_logger.info() << quadrille::attitude::attitudeStateName(m_last.state)
                            << ", nothing compared";
            return;
        }
        const Angles estimated = quadrille::attitude::anglesOf(m_gap->estimated);
        const Angles exact = quadrille::attitude::anglesOf(m_gap->exact);
        m_logger.info() << "roll " << estimated.roll << " pitch " << estimated.pitch << " heading "
                        << estimated.heading << ", exact " << exact.roll << ' ' << exact.pitch
                        << ' ' << exact.heading << ", gap tilt " << m_gap->tilt << " heading "
                        << m_gap->heading;
        m_gap.reset();
    }

    /** @brief Log the counts since the last such lines and the largest gaps, and start them again
     */
    void logCounts()
    {
        m_counts.missed = m_imu->missedSamples();
        m_counts.writtenOver = m_attitude->overwrittenSamples();
        m_counts.missing = m_sim.missingSamples();
        m_counts.backups = m_attitude->turnsWithoutSample();
        m_counts.unmatched = m_comparison.unmatched();
        m_logger.info() << "counts: " << m_counts.samples - m_logged.samples << " samples, "
                        << m_counts.missed - m_logged.missed << " missed by imu, "
                        << m_counts.writtenOver - m_logged.writtenOver << " written over, "
                        << m_counts.missing - m_logged.missing << " missing, "
                        << m_counts.backups - m_logged.backups << " turns of the backup";
        m_logger.info() << "largest gaps: tilt " << m_largestTilt << " heading " << m_largestHeading
                        << ", " << m_counts.compared - m_logged.compared << " compared, "
                        << m_counts.unmatched - m_logged.unmatched << " not; "
                        << m_counts.pressures - m_logged.pressures << " pressures, the last "
                        << m_pressure << " Pa";
        m_logged = m_counts;
        m_largestTilt = 0.0F;
        m_largestHeading = 0.0F;
    }

    quadrille::diag::Logger m_logger;
    const SimManager &m_sim;
    AttitudeManager *m_attitude{nullptr}; ///< Given by setManagers()
    const ImuManager *m_imu{nullptr};     ///< Given by setManagers()

    /** @brief Held by each access to what follows */
    std::mutex m_mutex;
    AttitudeComparison m_comparison;
    AttitudeData m_last;              ///< The last attitude told
    std::optional<AttitudeGap> m_gap; ///< The last gap; none once it is logged
    float m_pressure{0};              ///< The last pressure, in Pa
    float m_largestTilt{0};           ///< Since the last line of the counts, in degrees
    float m_largestHeading{0};        ///< The same, of the heading, without its sign
    Counts m_counts;                  ///< Since the start
    Counts m_logged;                  ///< What m_counts was at the last line
};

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

/** @brief Whether the exact poses are read */
enum class PosesResult : std::uint8_t
{
    OK,             ///< They are
    NOT_SUBSCRIBED, ///< gz-transport refused to read them
};

/**
 * @brief Read the exact poses of the world from Gazebo, given to the check from now on
 * @param node The node that reads them; made here, where what gz-transport throws is caught (CPP-5)
 * @param check What takes them; must outlive the node
 * @return Whether they are read: that one comes is told by isWithoutPoses()
 */
[[nodiscard]] PosesResult readPoses(std::optional<gz::transport::Node> &node, AttitudeCheck &check)
{
    try
    {
        node.emplace();
        return node->Subscribe(std::string{POSES_TOPIC}, &AttitudeCheck::onPoses, &check)
                   ? PosesResult::OK
                   : PosesResult::NOT_SUBSCRIBED;
    }
    catch (const std::exception &)
    {
        return PosesResult::NOT_SUBSCRIBED;
    }
}

} // namespace

int main()
{
    // Before any thread is made: each one inherits the mask.
    const sigset_t stopSignals = blockStopSignals();

    // The managers in the order of their dependencies, each used once its init() succeeded
    // (CPP-21).
    act::timer::TimerManager timers;
    try
    {
        timers.start({.name = "timers"});
    }
    catch (const std::system_error &)
    {
        std::cerr << "attitude-sim-check: the thread of the timers did not start\n";
        return EXIT_FAILURE;
    }
    SimManager sim{
        {.drone = std::string{DRONE}, .maxRotorSpeed = quadrille::sim::MOST_ROTOR_SPEED}};
    if (!sim.init())
    {
        // No logs yet: they read the time of sim.
        std::cerr << "attitude-sim-check: " << quadrille::sim::describe(sim.linkState()) << '\n';
        return EXIT_FAILURE;
    }
    const quadrille::time::Clocks clocks{.system = timers, .logical = sim.logicalTimers()};
    quadrille::diag::StdoutLogSink logSink;
    quadrille::diag::DiagManager diag{clocks, logSink};
    if (!diag.init())
    {
        std::cerr << "attitude-sim-check: the logs did not start\n";
        return EXIT_FAILURE;
    }
    const quadrille::diag::Logger &logger = diag.rootLogger();

    // The queues before the managers, which post to them until they are destroyed.
    quadrille::sim::StepActiveObject<quadrille::imu::ImuEvent, ImuManager::QUEUE_CAPACITY>
        imuEvents;
    quadrille::sim::StepActiveObject<quadrille::baro::BaroEvent,
                                     quadrille::baro::BaroManager::QUEUE_CAPACITY>
        baroEvents;
    quadrille::sim::StepActiveObject<quadrille::attitude::AttitudeEvent,
                                     AttitudeManager::QUEUE_CAPACITY>
        attitudeEvents;
    AttitudeCheck check{diag, sim};
    quadrille::esc::EscManager esc{diag, sim.escBackend()};
    if (!esc.init())
    {
        logger.error() << "esc did not start";
        return EXIT_FAILURE;
    }
    // The settings by default are those of the drone of Gazebo. The motors stay cut, as from their
    // start.
    quadrille::motor::MotorManager motor{diag, esc, quadrille::motor::MotorConfig{}};
    if (!motor.init())
    {
        logger.error() << "motor did not start";
        return EXIT_FAILURE;
    }
    // The managers are given their node; nothing is sent.
    quadrille::telemetry::SilentTelemetry telemetry{diag};
    quadrille::attitude::ComplementaryFilter filter;
    AttitudeManager attitude{clocks, diag, telemetry.root(), motor, filter, attitudeEvents, check};
    if (!attitude.init())
    {
        logger.error() << "attitude did not start";
        return EXIT_FAILURE;
    }
    quadrille::baro::BaroManager baro{clocks,
                                      diag,
                                      telemetry.root(),
                                      baroEvents,
                                      sim.baroBackend(),
                                      check};
    if (!baro.init())
    {
        logger.error() << "baro did not start";
        return EXIT_FAILURE;
    }
    // Neutral: Gazebo gives the measures in the axes of the drone, and their bias is what a
    // calibration leaves.
    ImuManager imu{clocks,
                   diag,
                   telemetry.root(),
                   imuEvents,
                   sim.imuBackend(),
                   check,
                   quadrille::imu::ImuConfig{}};
    if (!imu.init())
    {
        logger.error() << "imu did not start";
        return EXIT_FAILURE;
    }
    check.setManagers(attitude, imu);
    imuEvents.start(imu);
    baroEvents.start(baro);
    attitudeEvents.start(attitude);
    // Destroyed first: no new pose reaches the check once it is gone.
    std::optional<gz::transport::Node> poses;
    if (readPoses(poses, check) != PosesResult::OK)
    {
        logger.error() << "the exact poses are not read";
        return EXIT_FAILURE;
    }
    // From here on, each way out stops the steps first.
    sim.startSteps({imuEvents, baroEvents, attitudeEvents});
    logger.info() << "attitude-sim-check started";

    // The steps do the work, in the thread of sim; this one waits for a signal, for the end of the
    // link with Gazebo, or for the exact attitudes to be missing.
    int status = EXIT_SUCCESS;
    while (sigtimedwait(&stopSignals, nullptr, &LOOK_PERIOD) < 0)
    {
        const LinkState link = sim.linkState();
        if (link != LinkState::JOINED)
        {
            logger.error() << quadrille::sim::describe(link);
            status = EXIT_FAILURE;
            break;
        }
        if (check.isWithoutPoses())
        {
            logger.error() << "nothing came on " << POSES_TOPIC
                           << ": is the drone in the world? Else start both again";
            status = EXIT_FAILURE;
            break;
        }
    }
    sim.stop();
    return status;
}
