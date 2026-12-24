#include "flight_grading.hpp"

#include "flight_record.hpp"
#include "imu/models/vector3.hpp"
#include "scripted_flight.hpp"

#include <act_os/clock.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <numbers>
#include <optional>
#include <span>
#include <vector>

namespace quadrille::flight
{

namespace
{

    using act::os::Clock;
    using std::chrono::milliseconds;

    constexpr milliseconds MOST_TILT_TIME{100}; ///< To 90 % of the way, around X or Y
    constexpr milliseconds MOST_YAW_TIME{250};  ///< The same, around Z
    constexpr float REACHED = 0.9F;             ///< The share of the way that is timed
    constexpr float MOST_OVERSHOOT = 0.25F;     ///< As a share of the way
    constexpr float MOST_OTHER = 30.0F;         ///< Around an axis not asked to turn, degrees/s

    constexpr double IDLE_SPEED = 280.0;      ///< Of a rotor, in rad/s
    constexpr double IDLE_TOLERANCE = 0.2;    ///< As a share of it
    constexpr milliseconds SPIN_UP_TIME{200}; ///< For the rotors to reach it, the arming included

    constexpr double LEAST_HEIGHT = 3.0;     ///< From the climb to the cut, in m
    constexpr double MOST_HOVER_SPEED = 3.0; ///< Of a drone taken as still, in m/s

    constexpr milliseconds MOST_COMMANDS_TIME{
        100};                                     ///< From the arm switch off to the commands at 0
    constexpr milliseconds MOST_ROTORS_TIME{300}; ///< From there to the rotors stopped
    constexpr double STOPPED_ROTOR = 1.0;         ///< The speed a stopped rotor is under, rad/s

    /** @brief The degrees in a radian */
    constexpr float DEGREES = 180.0F / std::numbers::pi_v<float>;

    /** @brief The part of a list from a time to another one, which is not in it */
    template <typename TValue>
    std::span<const Timed<TValue>> between(const std::vector<Timed<TValue>> &list,
                                           Clock::time_point from,
                                           Clock::time_point to)
    {
        const auto first = std::ranges::lower_bound(list, from, {}, &Timed<TValue>::time);
        const auto last = std::ranges::lower_bound(first, list.end(), to, {}, &Timed<TValue>::time);
        return {first, last};
    }

    /** @brief The part of a list in a phase */
    template <typename TValue>
    std::span<const Timed<TValue>> inPhase(const std::vector<Timed<TValue>> &list,
                                           const FlightRecord &record,
                                           std::size_t phase)
    {
        return between(list, record.phases.at(phase), record.phases.at(phase + 1));
    }

    /**
     * @brief Find when the motors stopped
     * @param list Their speeds, or those asked of them
     * @param isStopped Whether a motor is stopped, from its speed
     * @return The time of the first speeds after which none turns; none when the last ones turn, or
     *         when there is none
     */
    std::optional<Clock::time_point> stoppedSince(std::span<const Timed<MotorSpeeds>> list,
                                                  bool (*isStopped)(double))
    {
        std::optional<Clock::time_point> since;
        for (const Timed<MotorSpeeds> &speeds : list)
        {
            if (!std::ranges::all_of(speeds.value, isStopped))
            {
                since.reset();
            }
            else if (!since.has_value())
            {
                since = speeds.time;
            }
        }
        return since;
    }

    /**
     * @brief Tell whether the motors turned just before a time
     * @param list Their speeds, or those asked of them
     * @param time The time
     * @param stopped The speed that a motor which turns is above
     * @return Whether each one did, by the last speeds before that time; false when there is none
     */
    bool wereTurning(const std::vector<Timed<MotorSpeeds>> &list,
                     Clock::time_point time,
                     double stopped)
    {
        const auto after = std::ranges::lower_bound(list, time, {}, &Timed<MotorSpeeds>::time);
        return after != list.begin() &&
               std::ranges::all_of(std::prev(after)->value,
                                   [stopped](double speed) { return speed > stopped; });
    }

    /** @brief The largest of two figures, for the logs: not a number as soon as one of them is not,
     *         so that the line shows it */
    float largestOf(float first, float second)
    {
        return std::isnan(first) || second <= first ? first : second;
    }

} // namespace

RatesGrade gradeRates(const FlightRecord &record,
                      std::size_t phase,
                      const std::optional<ScriptedTurn> &turn)
{
    const auto rates = inPhase(record.rates, record, phase);
    RatesGrade grade;
    // Each value is compared with its limit: one that is not a number is not within it.
    bool isWithin = !rates.empty();
    for (const Timed<imu::Vector3> &rate : rates)
    {
        for (float imu::Vector3::*const axis :
             std::array{&imu::Vector3::x, &imu::Vector3::y, &imu::Vector3::z})
        {
            const float degrees = rate.value.*axis * DEGREES;
            if (!turn.has_value() || axis != turn->axis)
            {
                isWithin = isWithin && std::fabs(degrees) < MOST_OTHER;
                grade.mostOther = largestOf(grade.mostOther, std::fabs(degrees));
                continue;
            }
            const float share = (degrees - turn->before) / (turn->asked - turn->before);
            isWithin = isWithin && share - 1.0F <= MOST_OVERSHOOT;
            grade.overshoot = largestOf(grade.overshoot, share - 1.0F);
            if (!(share >= REACHED))
            {
                grade.reachedAfter.reset();
            }
            else if (!grade.reachedAfter.has_value())
            {
                grade.reachedAfter = rate.time - record.phases.at(phase);
            }
        }
    }

    bool isTurnRight = true;
    if (turn.has_value())
    {
        const milliseconds most = turn->axis == &imu::Vector3::z ? MOST_YAW_TIME : MOST_TILT_TIME;
        isTurnRight = grade.reachedAfter.has_value() && *grade.reachedAfter <= most;
    }
    grade.isRight = isWithin && isTurnRight;
    return grade;
}

IdleGrade gradeIdle(const FlightRecord &record, std::size_t phase)
{
    const auto rotors =
        between(record.rotors, record.phases.at(phase) + SPIN_UP_TIME, record.phases.at(phase + 1));
    IdleGrade grade;
    if (rotors.empty())
    {
        return grade;
    }
    grade.furthest.fill(IDLE_SPEED);
    for (const Timed<MotorSpeeds> &speeds : rotors)
    {
        for (std::size_t rotor = 0; rotor < speeds.value.size(); ++rotor)
        {
            const double speed = speeds.value.at(rotor);
            double &furthest = grade.furthest.at(rotor);
            if (std::isnan(speed) ||
                std::fabs(speed - IDLE_SPEED) > std::fabs(furthest - IDLE_SPEED))
            {
                furthest = speed;
            }
        }
    }
    // Each speed, and not only the furthest one: one that is not a number is not at the idle.
    const auto isAtIdle = [](double speed) {
        return std::fabs(speed - IDLE_SPEED) <= IDLE_TOLERANCE * IDLE_SPEED;
    };
    grade.isRight = std::ranges::all_of(rotors, [isAtIdle](const Timed<MotorSpeeds> &speeds) {
        return std::ranges::all_of(speeds.value, isAtIdle);
    });
    return grade;
}

HeightGrade gradeClimb(const FlightRecord &record, std::size_t phase)
{
    const auto after = std::ranges::lower_bound(record.positions,
                                                record.phases.at(phase + 1),
                                                {},
                                                &Timed<Position>::time);
    HeightGrade grade;
    if (after != record.positions.end())
    {
        grade.height = after->value.z;
        grade.isRight = after->value.z > LEAST_HEIGHT;
    }
    return grade;
}

HeightGrade gradeLowest(const FlightRecord &record, std::size_t after, std::size_t until)
{
    const auto positions =
        between(record.positions, record.phases.at(after + 1), record.phases.at(until));
    HeightGrade grade;
    if (!positions.empty())
    {
        const auto heightOf = [](const Timed<Position> &position) { return position.value.z; };
        grade.height = heightOf(*std::ranges::min_element(positions, {}, heightOf));
        grade.isRight = std::ranges::all_of(
            positions,
            [](double height) { return height > LEAST_HEIGHT; },
            heightOf);
    }
    return grade;
}

HoverGrade gradeHover(const FlightRecord &record, std::size_t phase)
{
    const auto after = std::ranges::lower_bound(record.positions,
                                                record.phases.at(phase + 1),
                                                {},
                                                &Timed<Position>::time);
    HoverGrade grade;
    if (after == record.positions.begin() || after == record.positions.end())
    {
        return grade;
    }
    const auto before = std::prev(after);
    const double way = std::hypot(after->value.x - before->value.x,
                                  after->value.y - before->value.y,
                                  after->value.z - before->value.z);
    grade.speed = way / std::chrono::duration<double>{after->time - before->time}.count();
    grade.isRight = *grade.speed < MOST_HOVER_SPEED;
    return grade;
}

CutGrade gradeCut(const FlightRecord &record, std::size_t phase)
{
    CutGrade grade;
    const Clock::time_point start = record.phases.at(phase);
    grade.wereTurning = wereTurning(record.commands, start, 0.0) &&
                        wereTurning(record.rotors, start, STOPPED_ROTOR);
    const std::optional<Clock::time_point> commands =
        stoppedSince(inPhase(record.commands, record, phase),
                     [](double speed) { return speed <= 0.0; });
    if (!commands.has_value())
    {
        return grade;
    }
    grade.commandsAfter = *commands - start;
    const std::optional<Clock::time_point> rotors =
        stoppedSince(inPhase(record.rotors, record, phase),
                     [](double speed) { return speed < STOPPED_ROTOR; });
    if (rotors.has_value())
    {
        grade.rotorsAfter = std::max(*rotors - *commands, Clock::duration::zero());
        grade.isRight = grade.wereTurning && *grade.commandsAfter <= MOST_COMMANDS_TIME &&
                        *grade.rotorsAfter <= MOST_ROTORS_TIME;
    }
    return grade;
}

bool areSamplesWhole(const FlightRecord &record)
{
    return record.missingSamples == 0 && record.overwrittenSamples == 0;
}

} // namespace quadrille::flight
