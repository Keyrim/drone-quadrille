// esc-sim-check: each rotor of the simulated drone turned in its turn, with the code of the board,
// and its speed read from Gazebo. sim and esc are put together as in a flight controller; a timer
// of the logical clock sends the test sequence of the motors, in the steps of the simulation. In
// the last 500 ms of each phase, each rotor is to turn at its level times its highest speed, within
// 2 %, or under 1 rad/s when it is stopped. Once the sequence is over, the program stops the
// simulation, which is to stop the rotors within 1 s. It logs a line per phase, then passed or
// FAILED, and returns 0 or 1; SIGINT or SIGTERM stops the rotors, and fails it. Gazebo is started
// before it with scripts/gazebo.sh --own-motors (docs/process/tests.md).
//
// Usage: esc-sim-check

#include "diag/linux/stdout_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "esc/models/esc_commands.hpp"
#include "esc/services/esc_manager.hpp"
#include "motor_sequence.hpp"
#include "sim/constants/gazebo_model.hpp"
#include "sim/models/sim_motors.hpp"
#include "sim/services/sim_manager.hpp"
#include "sim/utilities/sim_motors_of.hpp"
#include "sim/utilities/time_of.hpp"
#include "time/types/clocks.hpp"

#include <act_os/clock.hpp>
#include <act_timer/abs_timer_manager.hpp>
#include <act_timer/timer.hpp>
#include <act_timer/timer_manager.hpp>

#include <gz/msgs/model.pb.h>
#include <gz/transport/Node.hh>

// The POSIX signals, which <csignal> does not declare.
#include <signal.h> // NOLINT(modernize-deprecated-headers,hicpp-deprecated-headers)

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <exception>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>

namespace
{

using quadrille::esc::ESC_OUTPUTS;
using quadrille::esc::EscCommands;
using quadrille::esc::EscManager;
using quadrille::esc::MotorSequence;
using quadrille::esc::SequencePhase;
using quadrille::sim::SimManager;
using std::chrono::milliseconds;

constexpr std::string_view DRONE = "quad"; ///< The drone in the world of cpp/lib/sim/gazebo/

/** @brief The topic of the joints of the drone, its rotors, without its autopilot */
constexpr std::string_view ROTORS_TOPIC = "/quad/rotors";

constexpr float LEVEL = 0.2F;         ///< The command of a motor that turns
constexpr float CLIMB_LEVEL = 0.866F; ///< That of the four to leave the ground: a thrust of 0.75

constexpr milliseconds TICK{1};          ///< The time between two commands, on the logical clock
constexpr milliseconds CHECKED_END{500}; ///< The end of a phase, whose speeds are checked
constexpr double TOLERANCE = 0.02;       ///< Of the speed of a rotor that turns, as a share of it
constexpr double STOPPED_BELOW = 1.0;    ///< The speed under which a rotor is stopped, in rad/s
constexpr std::chrono::seconds STOP_TIME{1}; ///< For the rotors to stop, in the time of Gazebo

/** @brief How long no speed may come, on the clock of the laptop, before none is taken to */
constexpr std::chrono::seconds SPEEDS_SILENCE{2};

/** @brief The time between two looks at the signals and at the end of the sequence */
constexpr timespec LOOK_PERIOD{.tv_sec = 0, .tv_nsec = 100'000'000};

/** @brief A speed per rotor, in rad/s of the rotor, without its direction */
using RotorSpeeds = std::array<double, ESC_OUTPUTS>;

/** @brief The speeds heard while a window was open */
struct HeardSpeeds
{
    std::uint32_t count{0}; ///< The messages heard
    RotorSpeeds lowest{};   ///< Of each rotor; meaningless when count is 0
    RotorSpeeds highest{};  ///< The same
};

/** @brief How the rotors stopped */
enum class StopResult : std::uint8_t
{
    OK,            ///< Each one is stopped, in time
    STILL_TURNING, ///< One still turned STOP_TIME later
    SILENT,        ///< No speed came any more
};

/** @brief Whether each rotor is stopped */
bool areStopped(const RotorSpeeds &speeds)
{
    return std::ranges::all_of(speeds, [](double speed) { return speed < STOPPED_BELOW; });
}

/**
 * @brief The speeds of the rotors, as Gazebo publishes them
 * @note It points at nothing, so that the subscriber that writes to it may share it: gz-transport
 *       may still hand it a message once unsubscribed, and it lives until that call returns.
 */
class RotorWatch
{
  public:
    /** @brief Take the joints of the drone, from the thread of gz-transport */
    void onRotors(const gz::msgs::Model &model)
    {
        RotorSpeeds speeds{};
        std::size_t found = 0;
        for (std::size_t rotor = 0; rotor < ESC_OUTPUTS; ++rotor)
        {
            const std::string name = "rotor_" + std::to_string(rotor) + "_joint";
            for (const gz::msgs::Joint &joint : model.joint())
            {
                if (joint.name() == name)
                {
                    speeds.at(rotor) =
                        std::fabs(joint.axis1().velocity()) * quadrille::sim::ROTOR_SPEED_SLOWDOWN;
                    ++found;
                    break;
                }
            }
        }
        if (found != ESC_OUTPUTS)
        {
            return;
        }

        const std::scoped_lock guard{m_mutex};
        m_last = speeds;
        m_lastTime = quadrille::sim::timeOf(model.header().stamp());
        ++m_count;
        if (m_window.has_value())
        {
            for (std::size_t rotor = 0; rotor < ESC_OUTPUTS; ++rotor)
            {
                double &lowest = m_window->lowest.at(rotor);
                double &highest = m_window->highest.at(rotor);
                lowest =
                    m_window->count == 0 ? speeds.at(rotor) : std::min(lowest, speeds.at(rotor));
                highest = std::max(highest, speeds.at(rotor));
            }
            ++m_window->count;
        }
        m_heard.notify_all();
    }

    /** @brief Keep, from now on, the lowest and the highest speed of each rotor */
    void openWindow()
    {
        const std::scoped_lock guard{m_mutex};
        m_window.emplace();
    }

    /** @return What was heard since openWindow(), nothing when it was not called */
    [[nodiscard]] HeardSpeeds closeWindow()
    {
        const std::scoped_lock guard{m_mutex};
        const HeardSpeeds heard = m_window.value_or(HeardSpeeds{});
        m_window.reset();
        return heard;
    }

    /** @brief Wait for the first speeds, SPEEDS_SILENCE at most; @return Whether they came */
    [[nodiscard]] bool waitForSpeeds()
    {
        std::unique_lock guard{m_mutex};
        return m_heard.wait_for(guard, SPEEDS_SILENCE, [this] { return m_count > 0; });
    }

    /** @return The time of the last speeds, in the time of Gazebo */
    [[nodiscard]] act::os::Clock::time_point lastTime() const
    {
        const std::scoped_lock guard{m_mutex};
        return m_lastTime;
    }

    /**
     * @brief Wait for each rotor to be stopped, STOP_TIME at most after a time, both in the time of
     *        the messages: the logical clock stands still once the simulation is stopped
     * @param from The time of the speeds when the stop was asked
     * @param speeds The last speeds heard
     * @return Whether they stopped
     */
    [[nodiscard]] StopResult waitForStop(act::os::Clock::time_point from, RotorSpeeds &speeds)
    {
        std::unique_lock guard{m_mutex};
        while (true)
        {
            const std::uint64_t seen = m_count;
            if (!m_heard.wait_for(guard, SPEEDS_SILENCE, [this, seen] { return m_count != seen; }))
            {
                return StopResult::SILENT;
            }
            speeds = m_last;
            const bool isLate = m_lastTime - from > STOP_TIME;
            if (isLate)
            {
                return StopResult::STILL_TURNING;
            }
            if (areStopped(m_last))
            {
                return StopResult::OK;
            }
        }
    }

  private:
    mutable std::mutex m_mutex;      ///< Held by each access to what follows
    std::condition_variable m_heard; ///< Told at each speeds
    RotorSpeeds m_last{};
    act::os::Clock::time_point m_lastTime;
    std::uint64_t m_count{0}; ///< The messages heard
    std::optional<HeardSpeeds> m_window;
};

/**
 * @brief The test sequence of the motors, sent by a timer of the logical clock, each phase checked
 *        on the speeds of the rotors
 */
class SequenceCheck
{
  public:
    /**
     * @brief Constructor
     * @param timers The timers of the logical clock; must outlive the check
     * @param logger What logs a line per phase; must outlive the check
     * @param esc What takes the commands; must outlive the check
     * @param rotors The speeds of the rotors; must outlive the check
     * @param maxSpeed The speed of a rotor at the command 1, in rad/s
     */
    SequenceCheck(act::timer::AbsTimerManager &timers,
                  const quadrille::diag::Logger &logger,
                  EscManager &esc,
                  RotorWatch &rotors,
                  double maxSpeed)
        : m_logger(logger),
          m_esc(esc),
          m_rotors(rotors),
          m_maxSpeed(maxSpeed),
          m_timer(timers, [this](act::timer::Timer::StartId /*start*/) { onTick(); })
    {
    }

    /** @brief Start the sequence; the steps of the simulation must be stopped before the check is
     *         destroyed */
    void start()
    {
        m_timer.startPeriodic(TICK);
    }

    /** @return Whether the sequence reached its last phase, from where nothing more is sent; from
     *          any thread */
    [[nodiscard]] bool isOver() const
    {
        return m_isOver.load();
    }

    /** @return Whether each phase so far had its speeds; once the steps are stopped, or over */
    [[nodiscard]] bool hasPassed() const
    {
        return !m_hasFailed;
    }

  private:
    /** @brief A turn of the sequence, in a step */
    void onTick()
    {
        if (m_isOver.load())
        {
            return;
        }
        const std::size_t phase = quadrille::esc::phaseAt(m_sequence, m_elapsed);
        if (phase != m_phase)
        {
            // Before the next command leaves: the speeds heard are all of this phase.
            judge(m_sequence.at(m_phase), m_rotors.closeWindow());
            m_phase = phase;
            m_inPhase = milliseconds{0};
        }
        // The last phase, stopped for good, is left to the stop of the simulation.
        if (m_phase == m_sequence.size() - 1)
        {
            m_isOver.store(true);
            return;
        }
        const SequencePhase &current = m_sequence.at(m_phase);
        if (m_inPhase == current.duration - CHECKED_END)
        {
            m_rotors.openWindow();
        }
        // What fails is logged by esc, and seen in the speeds.
        static_cast<void>(m_esc.send(current.levels));
        m_elapsed += TICK;
        m_inPhase += TICK;
    }

    /** @brief Check the speeds of a phase, and log its line */
    void judge(const SequencePhase &phase, const HeardSpeeds &heard)
    {
        RotorSpeeds expected{};
        RotorSpeeds furthest{}; // Of each rotor, the speed heard the furthest from the expected one
        bool isRight = heard.count > 0;
        for (std::size_t rotor = 0; rotor < ESC_OUTPUTS; ++rotor)
        {
            const double speed = static_cast<double>(phase.levels.at(rotor)) * m_maxSpeed;
            const double lowest = heard.lowest.at(rotor);
            const double highest = heard.highest.at(rotor);
            expected.at(rotor) = speed;
            furthest.at(rotor) =
                std::fabs(lowest - speed) > std::fabs(highest - speed) ? lowest : highest;
            const double gap = std::fabs(furthest.at(rotor) - speed);
            isRight = isRight && (speed > 0.0 ? gap <= TOLERANCE * speed : gap < STOPPED_BELOW);
        }
        m_hasFailed = m_hasFailed || !isRight;
        m_logger.info() << phase.name << ": " << furthest[0] << ' ' << furthest[1] << ' '
                        << furthest[2] << ' ' << furthest[3] << " rad/s, expected " << expected[0]
                        << ' ' << expected[1] << ' ' << expected[2] << ' ' << expected[3] << ", "
                        << heard.count << " speeds: " << (isRight ? "right" : "WRONG");
    }

  private:
    const quadrille::diag::Logger &m_logger;
    EscManager &m_esc;
    RotorWatch &m_rotors;
    double m_maxSpeed;

    MotorSequence m_sequence{quadrille::esc::sequenceOf(
        {"output 1", "output 2", "output 3", "output 4"}, LEVEL, CLIMB_LEVEL)};
    milliseconds m_elapsed{0}; ///< Since the start, on the logical clock: a TICK at each turn
    milliseconds m_inPhase{0}; ///< Since the start of the phase, the same way
    std::size_t m_phase{0};    ///< The phase that runs
    bool m_hasFailed{false};
    std::atomic<bool> m_isOver{false};
    act::timer::Timer m_timer; ///< Last: destroyed first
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

/** @brief Whether the speeds of the rotors are read */
enum class RotorsResult : std::uint8_t
{
    OK,             ///< They are
    NOT_SUBSCRIBED, ///< gz-transport refused to read them
};

/**
 * @brief Read the speeds of the rotors from Gazebo, given to the watch from now on
 * @param node The node that reads them; made here, where what gz-transport throws is caught (CPP-5)
 * @param rotors What takes them, shared with the subscriber
 * @return Whether they are read: that one comes is told by waitForSpeeds()
 */
[[nodiscard]] RotorsResult readRotors(std::optional<gz::transport::Node> &node,
                                      const std::shared_ptr<RotorWatch> &rotors)
{
    try
    {
        node.emplace();
        const std::function<void(const gz::msgs::Model &)> onRotors =
            [rotors](const gz::msgs::Model &model) { rotors->onRotors(model); };
        return node->Subscribe(std::string{ROTORS_TOPIC}, onRotors) ? RotorsResult::OK
                                                                    : RotorsResult::NOT_SUBSCRIBED;
    }
    catch (const std::exception &)
    {
        return RotorsResult::NOT_SUBSCRIBED;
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
        std::cerr << "esc-sim-check: the thread of the timers did not start\n";
        return EXIT_FAILURE;
    }
    const quadrille::sim::SimMotors motors = quadrille::sim::simMotorsOf(DRONE);
    SimManager sim{{.motors = motors}};
    if (!sim.init())
    {
        // No logs yet: they read the time of sim.
        std::cerr << "esc-sim-check: the clock of Gazebo was not read; start it first, with "
                     "scripts/gazebo.sh --own-motors\n";
        return EXIT_FAILURE;
    }
    const quadrille::time::Clocks clocks{.system = timers, .logical = sim.logicalTimers()};
    quadrille::diag::StdoutLogSink logSink;
    quadrille::diag::DiagManager diag{clocks, logSink};
    if (!diag.init())
    {
        std::cerr << "esc-sim-check: the logs did not start\n";
        return EXIT_FAILURE;
    }
    const quadrille::diag::Logger &logger = diag.rootLogger();

    EscManager esc{diag, sim.escBackend()};
    if (!esc.init())
    {
        logger.error() << "esc did not start";
        return EXIT_FAILURE;
    }

    const auto rotors = std::make_shared<RotorWatch>();
    std::optional<gz::transport::Node> node;
    if (readRotors(node, rotors) != RotorsResult::OK)
    {
        logger.error() << "the speeds of the rotors are not read";
        return EXIT_FAILURE;
    }
    if (!rotors->waitForSpeeds())
    {
        logger.error() << "no speed of a rotor on " << ROTORS_TOPIC
                       << ": start Gazebo with scripts/gazebo.sh --own-motors";
        return EXIT_FAILURE;
    }

    SequenceCheck check{sim.logicalTimers(), logger, esc, *rotors, motors.maxSpeed};
    // From here on, each way out stops the steps first.
    check.start();
    logger.info() << "esc-sim-check started";

    // The steps do the work, in the thread of gz-transport; this one waits for the end of the
    // sequence, or for a signal.
    bool isInterrupted = false;
    while (!isInterrupted && !check.isOver())
    {
        isInterrupted = sigtimedwait(&stopSignals, nullptr, &LOOK_PERIOD) >= 0;
    }

    // The stop of the simulation is what stops the rotors.
    const act::os::Clock::time_point stopAsked = rotors->lastTime();
    sim.stop();
    RotorSpeeds speeds{};
    const StopResult stopped = rotors->waitForStop(stopAsked, speeds);
    if (stopped == StopResult::SILENT)
    {
        logger.error() << "after the stop: no speed of a rotor any more";
    }
    else
    {
        logger.info() << "after the stop: " << speeds[0] << ' ' << speeds[1] << ' ' << speeds[2]
                      << ' ' << speeds[3]
                      << " rad/s: " << (stopped == StopResult::OK ? "right" : "WRONG");
    }
    if (isInterrupted)
    {
        logger.error() << "interrupted before the end of the sequence";
    }
    if (isInterrupted || !check.hasPassed() || stopped != StopResult::OK)
    {
        logger.error() << "FAILED";
        return EXIT_FAILURE;
    }
    logger.info() << "passed";
    return EXIT_SUCCESS;
}
