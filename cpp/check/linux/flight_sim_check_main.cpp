// flight-sim-check: the simulated drone flown by a script, with no radio and nobody at the sticks,
// by the components of flight-controller-sim. A backend of rc plays the flight of
// scripted_flight.hpp: the drone arms, climbs, turns each way around each axis, makes a full roll,
// then is disarmed in the air, about 14 s in all. The rates that attitude told, the commands sent
// to the rotors, the speeds of the rotors and the position are recorded, at their times in Gazebo;
// once the flight is over, each phase is graded on them by flight_grading.hpp, but the ones that
// only bring the drone back to a hover. It logs a line per phase, a second one for the rotors at
// the idle, the height of the climb, the speed at the end of each hover and the lowest height, one
// for the samples of the IMU, then passed or FAILED, and returns 0 or 1. Left cut in the air, the
// drone falls: start Gazebo again before another run. It waits for a paused Gazebo to go on, and
// fails when nothing comes from it any more, or at SIGINT or SIGTERM, which stop the rotors: the
// phases that are over are graded all the same. Gazebo is started before it with scripts/gazebo.sh
// (docs/process/tests.md). Not beside a program that flies the drone.
//
// Usage: flight-sim-check

#include "command_watch.hpp"
#include "diag/linux/stdout_log_sink.hpp"
#include "diag/services/diag_manager.hpp"
#include "diag/services/logger.hpp"
#include "flight_components.hpp"
#include "flight_grading.hpp"
#include "flight_record.hpp"
#include "flight_recorder.hpp"
#include "rotor_watch.hpp"
#include "scripted_flight.hpp"
#include "scripted_rc_backend.hpp"
#include "silent_telemetry.hpp"
#include "sim/services/sim_manager.hpp"
#include "sim/utilities/sensor_topics_of.hpp"
#include "sim/utilities/sim_motors_of.hpp"
#include "time/types/clocks.hpp"

#include <act_os/clock.hpp>
#include <act_timer/timer_manager.hpp>

#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/model.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/transport/Node.hh>

// The POSIX signals, which <csignal> does not declare.
#include <signal.h> // NOLINT(modernize-deprecated-headers,hicpp-deprecated-headers)

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <exception>
#include <functional>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

namespace
{

using quadrille::CommandWatch;
using quadrille::FlightComponents;
using quadrille::FlightRecorder;
using quadrille::ROTORS_TOPIC;
using quadrille::RotorWatch;
using quadrille::ScriptedRcBackend;
using quadrille::diag::Logger;
using quadrille::flight::FlightPhase;
using quadrille::flight::FlightRecord;
using quadrille::flight::PhaseCheck;
using quadrille::flight::SCRIPTED_FLIGHT;
using quadrille::sim::SimManager;

constexpr std::string_view WORLD = "flight"; ///< The world of cpp/lib/sim/gazebo/
constexpr std::string_view DRONE = "quad";   ///< The drone in it

/** @brief The topic of the exact poses of what moves in the world, the drone and its parts */
constexpr std::string_view POSES_TOPIC = "/world/flight/dynamic_pose/info";

/** @brief The time between two looks at the signals and at the end of the flight */
constexpr timespec LOOK_PERIOD{.tv_sec = 0, .tv_nsec = 100'000'000};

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

/** @brief What takes the topics of Gazebo, each shared with its subscriber */
struct Watches
{
    std::shared_ptr<RotorWatch> rotors;       ///< Tells whether Gazebo is there
    std::shared_ptr<FlightRecorder> recorder; ///< The rotors too, and the poses
    std::shared_ptr<CommandWatch> commands;   ///< The commands sent to the rotors
};

/** @brief Whether the topics are read */
enum class TopicsResult : std::uint8_t
{
    OK,             ///< They are
    NOT_SUBSCRIBED, ///< gz-transport refused one
};

/**
 * @brief Read the rotors, their commands and the poses, given to the watches from now on
 * @param node The node that reads them; made here, where what gz-transport throws is caught (CPP-5)
 * @param watches What takes them
 * @return Whether they are read: that the speeds come is told by RotorWatch::waitForSpeeds()
 */
[[nodiscard]] TopicsResult readTopics(std::optional<gz::transport::Node> &node,
                                      const Watches &watches)
{
    try
    {
        node.emplace();
        const std::function<void(const gz::msgs::Model &)> onRotors =
            [rotors = watches.rotors, recorder = watches.recorder](const gz::msgs::Model &model) {
                rotors->onRotors(model);
                recorder->onRotors(model);
            };
        const std::function<void(const gz::msgs::Pose_V &)> onPoses =
            [recorder = watches.recorder](const gz::msgs::Pose_V &poses) {
                recorder->onPoses(poses);
            };
        const std::function<void(const gz::msgs::Actuators &)> onSpeeds =
            [commands = watches.commands](const gz::msgs::Actuators &speeds) {
                commands->onSpeeds(speeds);
            };
        return node->Subscribe(std::string{ROTORS_TOPIC}, onRotors) &&
                       node->Subscribe(std::string{POSES_TOPIC}, onPoses) &&
                       node->Subscribe(quadrille::sim::simMotorsOf(DRONE).topic, onSpeeds)
                   ? TopicsResult::OK
                   : TopicsResult::NOT_SUBSCRIBED;
    }
    catch (const std::exception &)
    {
        return TopicsResult::NOT_SUBSCRIBED;
    }
}

/** @brief The milliseconds of a duration, for a line */
long long msOf(act::os::Clock::duration duration)
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();
}

/** @brief The end of a line */
std::string_view verdictOf(bool isRight)
{
    return isRight ? "right" : "WRONG";
}

/** @brief Grade the rates of a phase, and log its line; @return Whether it is right */
bool checkRates(const Logger &logger, const FlightRecord &record, std::size_t phase)
{
    const FlightPhase &played = SCRIPTED_FLIGHT.at(phase);
    const quadrille::flight::RatesGrade grade =
        quadrille::flight::gradeRates(record, phase, played.turn);
    if (!played.turn.has_value())
    {
        logger.info() << played.name << ": the three axes within " << grade.mostOther
                      << " degrees/s: " << verdictOf(grade.isRight);
        return grade.isRight;
    }
    constexpr float PERCENT = 100.0F;
    const long asked = std::lround(played.turn->asked);
    if (grade.reachedAfter.has_value())
    {
        logger.info() << played.name << ": 90 % of the way to " << asked << " degrees/s after "
                      << msOf(*grade.reachedAfter) << " ms, "
                      << std::lround(grade.overshoot * PERCENT) << " % past it, others within "
                      << grade.mostOther << ": " << verdictOf(grade.isRight);
    }
    else
    {
        logger.info() << played.name << ": not held at 90 % of the way to " << asked
                      << " degrees/s, others within " << grade.mostOther << ": "
                      << verdictOf(grade.isRight);
    }
    return grade.isRight;
}

/** @brief The same, of the rotors of the drone armed on the ground */
bool checkIdle(const Logger &logger, const FlightRecord &record, std::size_t phase)
{
    const quadrille::flight::IdleGrade grade = quadrille::flight::gradeIdle(record, phase);
    logger.info() << SCRIPTED_FLIGHT.at(phase).name << ": the rotors at " << grade.furthest[0]
                  << ' ' << grade.furthest[1] << ' ' << grade.furthest[2] << ' '
                  << grade.furthest[3] << " rad/s: " << verdictOf(grade.isRight);
    return grade.isRight;
}

/** @brief The same, of the height after a phase */
bool checkClimb(const Logger &logger, const FlightRecord &record, std::size_t phase)
{
    const quadrille::flight::HeightGrade grade = quadrille::flight::gradeClimb(record, phase);
    if (grade.height.has_value())
    {
        logger.info() << SCRIPTED_FLIGHT.at(phase).name << ": " << *grade.height
                      << " m up at the end: " << verdictOf(grade.isRight);
    }
    else
    {
        logger.info() << SCRIPTED_FLIGHT.at(phase).name
                      << ": no position came: " << verdictOf(grade.isRight);
    }
    return grade.isRight;
}

/** @brief The same, of the speed that the next phase turns from */
bool checkHover(const Logger &logger, const FlightRecord &record, std::size_t phase)
{
    const quadrille::flight::HoverGrade grade = quadrille::flight::gradeHover(record, phase);
    if (grade.speed.has_value())
    {
        logger.info() << SCRIPTED_FLIGHT.at(phase).name << ": " << *grade.speed
                      << " m/s at the end: " << verdictOf(grade.isRight);
    }
    else
    {
        logger.info() << SCRIPTED_FLIGHT.at(phase).name
                      << ": no position came: " << verdictOf(grade.isRight);
    }
    return grade.isRight;
}

/** @brief The same, of the lowest height from the end of the climb to the start of a phase */
bool checkLowest(const Logger &logger, const FlightRecord &record, std::size_t phase)
{
    const auto *const climb =
        std::ranges::find(SCRIPTED_FLIGHT, PhaseCheck::CLIMB, &FlightPhase::check);
    const quadrille::flight::HeightGrade grade =
        quadrille::flight::gradeLowest(record,
                                       static_cast<std::size_t>(climb - SCRIPTED_FLIGHT.begin()),
                                       phase);
    if (grade.height.has_value())
    {
        logger.info() << "from the climb to the cut: " << *grade.height
                      << " m up at the lowest: " << verdictOf(grade.isRight);
    }
    else
    {
        logger.info() << "from the climb to the cut: no position came: "
                      << verdictOf(grade.isRight);
    }
    return grade.isRight;
}

/** @brief The same, of the stop of the motors */
bool checkCut(const Logger &logger, const FlightRecord &record, std::size_t phase)
{
    const quadrille::flight::CutGrade grade = quadrille::flight::gradeCut(record, phase);
    const std::string_view name = SCRIPTED_FLIGHT.at(phase).name;
    if (!grade.wereTurning)
    {
        logger.info() << name
                      << ": the motors did not all turn before it: " << verdictOf(grade.isRight);
    }
    else if (!grade.commandsAfter.has_value())
    {
        logger.info() << name << ": the commands do not stay at 0: " << verdictOf(grade.isRight);
    }
    else if (!grade.rotorsAfter.has_value())
    {
        logger.info() << name << ": the commands at 0 after " << msOf(*grade.commandsAfter)
                      << " ms, the rotors do not stop: " << verdictOf(grade.isRight);
    }
    else
    {
        logger.info() << name << ": the commands at 0 after " << msOf(*grade.commandsAfter)
                      << " ms, the rotors stopped " << msOf(*grade.rotorsAfter)
                      << " ms later: " << verdictOf(grade.isRight);
    }
    return grade.isRight;
}

/** @brief Check a phase as its script says, and log its lines; @return Whether it is right */
bool checkPhase(const Logger &logger, const FlightRecord &record, std::size_t phase)
{
    switch (SCRIPTED_FLIGHT.at(phase).check)
    {
        case PhaseCheck::NONE:
            return true;
        case PhaseCheck::RATES:
            return checkRates(logger, record, phase);
        case PhaseCheck::IDLE:
        {
            const bool areRatesRight = checkRates(logger, record, phase);
            return checkIdle(logger, record, phase) && areRatesRight;
        }
        case PhaseCheck::CLIMB:
        {
            const bool areRatesRight = checkRates(logger, record, phase);
            return checkClimb(logger, record, phase) && areRatesRight;
        }
        case PhaseCheck::HOVER:
        {
            const bool areRatesRight = checkRates(logger, record, phase);
            return checkHover(logger, record, phase) && areRatesRight;
        }
        case PhaseCheck::CUT:
        {
            const bool isHeightRight = checkLowest(logger, record, phase);
            return checkCut(logger, record, phase) && isHeightRight;
        }
    }
    return false;
}

/**
 * @brief Check the phases that are over and the samples, and log their lines
 * @param logger What logs them
 * @param record The flight
 * @param realTimeFactor How fast Gazebo went, for the line of the samples
 * @return Whether the flight was played to its end, and each line is right
 */
bool checkFlight(const Logger &logger, const FlightRecord &record, double realTimeFactor)
{
    const std::size_t over = record.phases.empty() ? 0 : record.phases.size() - 1;
    bool isRight = over == SCRIPTED_FLIGHT.size();
    for (std::size_t phase = 0; phase < over; ++phase)
    {
        isRight = checkPhase(logger, record, phase) && isRight;
    }
    const bool areSamplesWhole = quadrille::flight::areSamplesWhole(record);
    logger.info() << "samples of the IMU: " << record.missingSamples << " missing, "
                  << record.overwrittenSamples << " written over, Gazebo at " << realTimeFactor
                  << " of the real time: " << verdictOf(areSamplesWhole);
    return isRight && areSamplesWhole;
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
        std::cerr << "flight-sim-check: the thread of the timers did not start\n";
        return EXIT_FAILURE;
    }
    SimManager sim{{.sensors = quadrille::sim::sensorTopicsOf(WORLD, DRONE),
                    .motors = quadrille::sim::simMotorsOf(DRONE)}};
    if (!sim.init())
    {
        // No logs yet: they read the time of sim.
        std::cerr << "flight-sim-check: no time came from Gazebo, or gz-transport refused a topic; "
                     "start Gazebo first, with scripts/gazebo.sh\n";
        return EXIT_FAILURE;
    }
    const quadrille::time::Clocks clocks{.system = timers, .logical = sim.logicalTimers()};
    quadrille::diag::StdoutLogSink logSink;
    quadrille::diag::DiagManager diag{clocks, logSink};
    if (!diag.init())
    {
        std::cerr << "flight-sim-check: the logs did not start\n";
        return EXIT_FAILURE;
    }
    const Logger &logger = diag.rootLogger();

    // The topics before the flight: gz-transport takes a while to find who gives them.
    const Watches watches{.rotors = std::make_shared<RotorWatch>(),
                          .recorder = std::make_shared<FlightRecorder>(DRONE),
                          .commands = std::make_shared<CommandWatch>(sim.logicalTimers())};
    std::optional<gz::transport::Node> node;
    if (readTopics(node, watches) != TopicsResult::OK)
    {
        watches.commands->stop();
        logger.error() << "the rotors, their commands or the poses are not read";
        return EXIT_FAILURE;
    }
    if (!watches.rotors->waitForSpeeds())
    {
        watches.commands->stop();
        logger.error() << "no speed of a rotor on " << ROTORS_TOPIC
                       << ": start Gazebo with scripts/gazebo.sh";
        return EXIT_FAILURE;
    }

    // The components are given their node; nothing is sent.
    quadrille::telemetry::SilentTelemetry telemetry{diag};
    // Before the components, whose rc starts its beat: it outlives them.
    ScriptedRcBackend radio{clocks, SCRIPTED_FLIGHT};
    // The way out from here on, as in flight-controller-sim: no step runs once sim.stop() returned,
    // and nothing calls rc once radio.stop() did. Then the components may go.
    const auto stopProgram = [&]() {
        sim.stop();
        radio.stop();
        watches.commands->stop();
    };
    FlightComponents components{clocks, diag, sim, radio, *watches.recorder};
    if (components.start(telemetry.root()) != FlightComponents::StartResult::OK)
    {
        stopProgram();
        return EXIT_FAILURE;
    }
    // Last, once everything is made.
    components.startSteps();
    logger.info() << "flight-sim-check started";

    // The steps do the work, in the thread of gz-transport; this one waits for the end of the
    // flight, for a signal, for a sensor that gives nothing, or for Gazebo to be gone.
    bool isInterrupted = false;
    bool isGone = false;
    std::vector<std::string> silent;
    while (!radio.isOver() && !isInterrupted && !isGone && silent.empty())
    {
        isInterrupted = sigtimedwait(&stopSignals, nullptr, &LOOK_PERIOD) >= 0;
        isGone = watches.rotors->isSilent();
        silent = sim.silentTopics();
    }
    stopProgram();

    if (isInterrupted)
    {
        logger.error() << "interrupted before the end of the flight";
    }
    if (isGone)
    {
        logger.error() << "no speed of a rotor any more: is Gazebo gone?";
    }
    for (const std::string &topic : silent)
    {
        logger.error() << "nothing came on " << topic
                       << ": is the drone in the world? Else start both again";
    }

    FlightRecord record = watches.recorder->record();
    record.phases = radio.phaseTimes();
    record.commands = watches.commands->commands();
    record.missingSamples = sim.missingSamples();
    record.overwrittenSamples = components.overwrittenSamples();
    if (!checkFlight(logger, record, watches.recorder->realTimeFactor()))
    {
        logger.error() << "FAILED";
        return EXIT_FAILURE;
    }
    logger.info() << "passed";
    return EXIT_SUCCESS;
}
