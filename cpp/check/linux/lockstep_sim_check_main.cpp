// lockstep-sim-check: what a step of the lockstep costs Gazebo, with the flight code of the drone
// in the loop, on one transport or the other. sim, imu, baro, attitude, esc and motor are put
// together as in a flight controller; at each step, a small equal thrust is asked of the four
// motors, so each answer carries speeds, and the drone stays on the ground. Two phases of the same
// length: the real-time factor 1, then 100 asked, more than the laptop reaches, so that Gazebo goes
// as fast as it can. After each, it logs, on two lines, the transport, the steps, the real-time
// factor (simulated over real time), the wait of Gazebo for an answer (mean, median, 99 %,
// longest), the samples missing and written over, and the turns of attitude without a sample. It
// asks the factor 1 again before it ends, whatever ends it, then logs passed or FAILED, and returns
// 0 or 1. It fails when a sample is missing or written over, when no step runs in a phase, when the
// link with Gazebo ends, or at SIGINT or SIGTERM. Gazebo is started before it with
// scripts/gazebo.sh --own-motors (docs/process/tests.md). Its figures are wrong when something else
// loads the laptop.
//
// Usage: lockstep-sim-check [--udp] [--seconds <n>]
//   --udp          join Gazebo over UDP, rather than over its Unix socket
//   --seconds <n>  the length of each phase, in seconds of real time, 1 to 60; 10 by default

#include "attitude/models/attitude_data.hpp"
#include "attitude/services/abs_attitude_listener.hpp"
#include "attitude/services/attitude_manager.hpp"
#include "attitude/types/attitude_event.hpp"
#include "baro/models/baro_data.hpp"
#include "baro/services/abs_baro_listener.hpp"
#include "baro/services/baro_manager.hpp"
#include "baro/types/baro_event.hpp"
#include "diag/linux/stdout_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "esc/services/esc_manager.hpp"
#include "imu/models/imu_config.hpp"
#include "imu/services/imu_manager.hpp"
#include "imu/types/imu_event.hpp"
#include "motor/models/motor_config.hpp"
#include "motor/services/motor_manager.hpp"
#include "silent_telemetry.hpp"
#include "sim/constants/gazebo_model.hpp"
#include "sim/services/abs_step_queue.hpp"
#include "sim/services/sim_manager.hpp"
#include "sim/services/step_active_object.hpp"
#include "sim/types/link_state.hpp"
#include "sim/types/step_transport_kind.hpp"
#include "sim/utilities/describe.hpp"
#include "time/types/clocks.hpp"
#include "wait_figures.hpp"

#include <act_os/clock.hpp>
#include <act_timer/timer_manager.hpp>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/physics.pb.h>
#include <gz/transport/Node.hh>

// The POSIX signals, which <csignal> does not declare.
#include <signal.h> // NOLINT(modernize-deprecated-headers,hicpp-deprecated-headers)

#include <atomic>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <exception>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

namespace
{

using quadrille::attitude::AttitudeManager;
using quadrille::esc::EscManager;
using quadrille::imu::ImuManager;
using quadrille::motor::MotorManager;
using quadrille::sim::LinkState;
using quadrille::sim::SimManager;
using quadrille::sim::StepTransportKind;
using quadrille::sim::WaitFigures;
using std::chrono::milliseconds;

constexpr std::string_view DRONE = "quad"; ///< The drone in the world of cpp/lib/sim/gazebo/

/** @brief The service that sets the physics of the world */
constexpr std::string_view PHYSICS_SERVICE = "/world/flight/set_physics";

constexpr double STEP_SIZE = 0.001; ///< The step of the world, in s, which the service takes too
constexpr double REAL_TIME = 1.0;   ///< The factor of the first phase, and of the world after
constexpr double FLAT_OUT = 100.0;  ///< That of the second one; Gazebo ignores 0
constexpr unsigned SERVICE_TIMEOUT = 2000; ///< For the answer of the service, in ms

constexpr float THRUST = 0.02F; ///< The thrust of each motor, too low to leave the ground

constexpr std::uint32_t DEFAULT_SECONDS = 10;
constexpr std::uint32_t MOST_SECONDS = 60; ///< Bounds what the waits of a phase take

constexpr std::size_t STEPS_PER_SECOND = 1000; ///< Of simulated time
constexpr double NS_PER_US = 1000.0;           ///< The waits are kept in ns, and logged in us

/** @brief The start of a phase left out of its figures: the service answers before the factor is
 *         applied */
constexpr milliseconds SETTLING{500};

/** @brief The time between two looks at the signals and at the link with Gazebo */
constexpr timespec LOOK_PERIOD{.tv_sec = 0, .tv_nsec = 100'000'000};

/** @brief What the arguments ask */
struct Options
{
    StepTransportKind transport{StepTransportKind::UNIX};
    std::uint32_t seconds{DEFAULT_SECONDS}; ///< The length of each phase
};

/** @return What the arguments ask; nothing when they are not those of the usage */
std::optional<Options> optionsOf(std::span<char *const> arguments)
{
    Options options;
    for (std::size_t index = 0; index < arguments.size(); ++index)
    {
        const std::string_view argument{arguments[index]};
        if (argument == "--udp")
        {
            options.transport = StepTransportKind::UDP;
        }
        else if (argument == "--seconds" && index + 1 < arguments.size())
        {
            const std::string_view value{arguments[++index]};
            const char *const valueEnd = std::to_address(value.end());
            const auto [end, error] =
                std::from_chars(std::to_address(value.begin()), valueEnd, options.seconds);
            if (error != std::errc{} || end != valueEnd || options.seconds == 0 ||
                options.seconds > MOST_SECONDS)
            {
                return std::nullopt;
            }
        }
        else
        {
            return std::nullopt;
        }
    }
    return options;
}

/** @brief What the baro and the attitude are told, which the check has no use of */
class Unused final : public quadrille::baro::AbsBaroListener,
                     public quadrille::attitude::AbsAttitudeListener
{
  public:
    void onBaroData(const quadrille::baro::BaroData & /*data*/) override
    {
    }

    void onAttitude(const quadrille::attitude::AttitudeData & /*data*/) override
    {
    }
};

/** @brief The samples lost and the turns of the backup, each since the start */
struct Losses
{
    std::uint32_t missing{0};     ///< The samples that never came from Gazebo
    std::uint32_t writtenOver{0}; ///< Those missed by imu, or written over in attitude
    std::uint32_t backups{0};     ///< The turns of attitude without a sample
};

/** @brief What the steps of a phase gave */
struct Measures
{
    std::vector<std::int64_t> waits;             ///< The wait of Gazebo before each step, in ns
    act::os::Clock::duration simulated{0};       ///< From the first step kept to the last one
    std::chrono::steady_clock::duration real{0}; ///< The same, in real time
};

/**
 * @brief What runs last in each step: asks the thrusts of the motors, and keeps the wait of Gazebo
 *        while a phase is measured
 * @note A queue with no message, emptied after those of the components. It is emptied more than
 *       once in a step, and while no step runs: a new step is told by the logical time.
 */
class StepProbe final : public quadrille::sim::AbsStepQueue
{
  public:
    /**
     * @brief Constructor
     * @param sim What says the time and the wait of a step; must outlive the probe
     * @param motor What takes the thrusts; must outlive the probe
     * @param imu What counts the samples it missed; must outlive the probe
     * @param attitude What counts those written over; must outlive the probe
     */
    StepProbe(SimManager &sim,
              MotorManager &motor,
              const ImuManager &imu,
              const AttitudeManager &attitude)
        : m_sim(sim),
          m_motor(motor),
          m_imu(imu),
          m_attitude(attitude)
    {
    }

    bool runUntilIdle() override
    {
        const act::os::Clock::time_point time = m_sim.logicalTimers().now();
        if (time == m_step)
        {
            return false;
        }
        m_step = time;
        // What fails is logged by esc.
        static_cast<void>(m_motor.apply(
            {.frontRight = THRUST, .rearLeft = THRUST, .frontLeft = THRUST, .rearRight = THRUST}));
        // Read here: imu gives it to its own thread only, that of the steps.
        m_missed.store(m_imu.missedSamples(), std::memory_order_relaxed);

        const std::scoped_lock guard{m_mutex};
        // No allocation in a step: what would not fit is left out, which no factor asked reaches.
        if (!m_isMeasuring || m_measures.waits.size() == m_measures.waits.capacity())
        {
            return false;
        }
        const auto now = std::chrono::steady_clock::now();
        if (m_measures.waits.empty())
        {
            m_firstStep = time;
            m_firstArrival = now;
        }
        m_measures.waits.push_back(m_sim.lastWaitNs());
        m_measures.simulated = time - m_firstStep;
        m_measures.real = now - m_firstArrival;
        return false;
    }

    /** @brief Keep, from the next step on, the waits, in room made before; from any thread */
    void open(std::vector<std::int64_t> room)
    {
        const std::scoped_lock guard{m_mutex};
        m_measures = {.waits = std::move(room)};
        m_isMeasuring = true;
    }

    /** @return What was kept since open(); from any thread */
    [[nodiscard]] Measures close()
    {
        const std::scoped_lock guard{m_mutex};
        m_isMeasuring = false;
        return std::exchange(m_measures, {});
    }

    /** @return The losses since the start; from any thread */
    [[nodiscard]] Losses losses() const
    {
        return {.missing = m_sim.missingSamples(),
                .writtenOver =
                    m_missed.load(std::memory_order_relaxed) + m_attitude.overwrittenSamples(),
                .backups = m_attitude.turnsWithoutSample()};
    }

  private:
    SimManager &m_sim;
    MotorManager &m_motor;
    const ImuManager &m_imu;
    const AttitudeManager &m_attitude;

    act::os::Clock::time_point m_step; ///< The time of the last step; of the thread of the steps
    std::atomic<std::uint32_t> m_missed{0}; ///< The samples that imu missed

    std::mutex m_mutex; ///< Held by each access to what follows
    bool m_isMeasuring{false};
    Measures m_measures;
    act::os::Clock::time_point m_firstStep;
    std::chrono::steady_clock::time_point m_firstArrival;
};

/** @brief Whether the factor of the world is set */
enum class FactorResult : std::uint8_t
{
    OK,      ///< Gazebo took the request
    REFUSED, ///< It answered no, or did not answer in time
};

/**
 * @brief Ask a real-time factor of the world
 * @param node The node that asks; made at the first call, here, where what gz-transport throws is
 *        caught (CPP-5)
 * @param factor The factor, above 0
 */
[[nodiscard]] FactorResult askFactor(std::optional<gz::transport::Node> &node, double factor)
{
    try
    {
        if (!node.has_value())
        {
            node.emplace();
        }
        gz::msgs::Physics request;
        request.set_max_step_size(STEP_SIZE);
        request.set_real_time_factor(factor);
        gz::msgs::Boolean answer;
        bool isDone = false;
        const bool isAnswered =
            node->Request(std::string{PHYSICS_SERVICE}, request, SERVICE_TIMEOUT, answer, isDone);
        return isAnswered && isDone && answer.data() ? FactorResult::OK : FactorResult::REFUSED;
    }
    catch (const std::exception &)
    {
        return FactorResult::REFUSED;
    }
}

/** @brief How a wait ended */
enum class WaitResult : std::uint8_t
{
    OK,          ///< The time passed
    INTERRUPTED, ///< A signal came
    LINK_ENDED,  ///< The link with Gazebo ended
};

/** @brief Wait for a time, for a signal, or for the end of the link */
[[nodiscard]] WaitResult waitFor(milliseconds time, const sigset_t &signals, const SimManager &sim)
{
    const auto end = std::chrono::steady_clock::now() + time;
    while (std::chrono::steady_clock::now() < end)
    {
        if (sigtimedwait(&signals, nullptr, &LOOK_PERIOD) >= 0)
        {
            return WaitResult::INTERRUPTED;
        }
        if (sim.linkState() != LinkState::JOINED)
        {
            return WaitResult::LINK_ENDED;
        }
    }
    return WaitResult::OK;
}

/** @brief What runs a phase works with */
struct Bench
{
    const Options &options;
    const sigset_t &stopSignals;
    const SimManager &sim;
    StepProbe &probe;
    std::optional<gz::transport::Node> &node;
    const quadrille::diag::Logger &logger;
};

/**
 * @brief Run a phase at a factor, and log its liness
 * @return Whether it passed; the reason logged when not
 */
[[nodiscard]] bool runPhase(const Bench &bench, double factor)
{
    const Losses before = bench.probe.losses();
    if (askFactor(bench.node, factor) != FactorResult::OK)
    {
        bench.logger.error() << "the real-time factor is not set by " << PHYSICS_SERVICE;
        return false;
    }
    // Room for a step each millisecond at the highest factor asked, and a second more; written
    // once here, so that no page of it is first touched in a step.
    std::vector<std::int64_t> room((bench.options.seconds + 1) * STEPS_PER_SECOND *
                                   static_cast<std::size_t>(FLAT_OUT));
    room.clear();

    WaitResult waited = waitFor(SETTLING, bench.stopSignals, bench.sim);
    if (waited == WaitResult::OK)
    {
        bench.probe.open(std::move(room));
        waited = waitFor(std::chrono::seconds{bench.options.seconds}, bench.stopSignals, bench.sim);
    }
    Measures measures = bench.probe.close();
    switch (waited)
    {
        case WaitResult::OK:
            break;
        case WaitResult::INTERRUPTED:
            bench.logger.error() << "interrupted before the end of the phases";
            return false;
        case WaitResult::LINK_ENDED:
            bench.logger.error() << quadrille::sim::describe(bench.sim.linkState());
            return false;
    }
    if (measures.real <= std::chrono::steady_clock::duration::zero())
    {
        bench.logger.error() << "no step in the phase: is Gazebo paused?";
        return false;
    }

    const Losses after = bench.probe.losses();
    const std::uint32_t missing = after.missing - before.missing;
    const std::uint32_t writtenOver = after.writtenOver - before.writtenOver;
    const std::size_t steps = measures.waits.size();
    const WaitFigures figures = quadrille::sim::figuresOf(measures.waits);
    const double realTimeFactor = std::chrono::duration<double>(measures.simulated) /
                                  std::chrono::duration<double>(measures.real);
    // Two lines: one would be cut, longer than a line of the logs.
    const std::string_view transport =
        bench.options.transport == StepTransportKind::UDP ? "udp" : "unix";
    const auto asked = static_cast<std::uint32_t>(factor);
    bench.logger.info() << transport << ", factor " << asked << " asked: " << steps
                        << " steps, real-time factor " << realTimeFactor << ", " << missing
                        << " missing, " << writtenOver << " written over, "
                        << after.backups - before.backups << " turns without sample";
    bench.logger.info() << transport << ", factor " << asked << " asked: wait in us: mean "
                        << figures.mean / NS_PER_US << ", median " << figures.median / NS_PER_US
                        << ", 99 % " << figures.percentile99 / NS_PER_US << ", longest "
                        << figures.longest / NS_PER_US;
    return missing == 0 && writtenOver == 0;
}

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

int main(int argc, char *argv[])
{
    const std::optional<Options> options =
        optionsOf(std::span{argv, static_cast<std::size_t>(argc)}.subspan(1));
    if (!options.has_value())
    {
        std::cerr << "usage: lockstep-sim-check [--udp] [--seconds <1 to " << MOST_SECONDS
                  << ">]\n";
        return EXIT_FAILURE;
    }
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
        std::cerr << "lockstep-sim-check: the thread of the timers did not start\n";
        return EXIT_FAILURE;
    }
    SimManager sim{{.drone = std::string{DRONE},
                    .transport = options->transport,
                    .maxRotorSpeed = quadrille::sim::MOST_ROTOR_SPEED}};
    // From here on, each way out stops sim first: once stop() has returned, no step runs, so none
    // calls what is being destroyed.
    if (!sim.init())
    {
        // No logs yet: they read the time of sim.
        std::cerr << "lockstep-sim-check: " << quadrille::sim::describe(sim.linkState()) << '\n';
        sim.stop();
        return EXIT_FAILURE;
    }
    const quadrille::time::Clocks clocks{.system = timers, .logical = sim.logicalTimers()};
    quadrille::diag::StdoutLogSink logSink;
    quadrille::diag::DiagManager diag{clocks, logSink};
    if (!diag.init())
    {
        std::cerr << "lockstep-sim-check: the logs did not start\n";
        sim.stop();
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
    Unused unused;
    // The managers are given their node; nothing is sent.
    quadrille::telemetry::SilentTelemetry telemetry{diag};
    AttitudeManager attitude{clocks, diag, telemetry.root(), attitudeEvents, unused};
    if (!attitude.init())
    {
        logger.error() << "attitude did not start";
        sim.stop();
        return EXIT_FAILURE;
    }
    quadrille::baro::BaroManager baro{clocks,
                                      diag,
                                      telemetry.root(),
                                      baroEvents,
                                      sim.baroBackend(),
                                      unused};
    if (!baro.init())
    {
        logger.error() << "baro did not start";
        sim.stop();
        return EXIT_FAILURE;
    }
    // Neutral: Gazebo gives the measures in the axes of the drone, and their bias is what a
    // calibration leaves.
    ImuManager imu{clocks,
                   diag,
                   telemetry.root(),
                   imuEvents,
                   sim.imuBackend(),
                   attitude,
                   quadrille::imu::ImuConfig{}};
    if (!imu.init())
    {
        logger.error() << "imu did not start";
        sim.stop();
        return EXIT_FAILURE;
    }
    EscManager esc{diag, sim.escBackend()};
    if (!esc.init())
    {
        logger.error() << "esc did not start";
        sim.stop();
        return EXIT_FAILURE;
    }
    // The settings by default are those of the drone of Gazebo.
    MotorManager motor{diag, esc, quadrille::motor::MotorConfig{}};
    if (!motor.init())
    {
        logger.error() << "motor did not start";
        sim.stop();
        return EXIT_FAILURE;
    }
    motor.release();
    imuEvents.start(imu);
    baroEvents.start(baro);
    attitudeEvents.start(attitude);
    StepProbe probe{sim, motor, imu, attitude};
    sim.startSteps({imuEvents, baroEvents, attitudeEvents, probe});
    logger.info() << "lockstep-sim-check started";

    // The steps do the work, in the thread of sim; this one sets the factor of each phase.
    std::optional<gz::transport::Node> node;
    const Bench bench{.options = *options,
                      .stopSignals = stopSignals,
                      .sim = sim,
                      .probe = probe,
                      .node = node,
                      .logger = logger};
    bool hasPassed = runPhase(bench, REAL_TIME) && runPhase(bench, FLAT_OUT);
    // Whatever ended the phases, and before the drone leaves: the world goes on as it started.
    if (askFactor(node, REAL_TIME) != FactorResult::OK)
    {
        logger.error() << "the real-time factor is not set back to 1";
        hasPassed = false;
    }
    sim.stop();
    if (!hasPassed)
    {
        logger.error() << "FAILED";
        return EXIT_FAILURE;
    }
    logger.info() << "passed";
    return EXIT_SUCCESS;
}
