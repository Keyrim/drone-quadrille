#pragma once

#include "flight_record.hpp"
#include "scripted_flight.hpp"

#include <act_os/clock.hpp>

#include <cstddef>
#include <optional>

// The grades of a scripted flight, from what was seen of it: each is right within the limits
// written in flight_grading.cpp, and wrong when nothing was seen. A phase is its place in
// FlightRecord::phases, where the time of its end is.
namespace quadrille::flight
{

/** @brief How the drone turned in a phase */
struct RatesGrade
{
    /** @brief From the phase given to rc to the first rate after which each one is at 90 % of the
     *         way to the rate asked, or past it, until the end of the phase; none when the last one
     *         is not, or when no axis is asked to turn */
    std::optional<act::os::Clock::duration> reachedAfter;
    float overshoot{0}; ///< How far it went past the rate asked, as a share of the way to it
    float mostOther{0}; ///< The largest rate around an axis not asked to turn, in degrees/s
    bool isRight{false};
};

/** @brief How the rotors turned at the idle */
struct IdleGrade
{
    MotorSpeeds furthest{}; ///< Of each rotor, the speed the furthest from the one of the idle
    bool isRight{false};
};

/** @brief How high the drone was */
struct HeightGrade
{
    std::optional<double> height; ///< In m; none when no position came
    bool isRight{false};
};

/** @brief How still the drone was after a phase */
struct HoverGrade
{
    /** @brief In m/s, whatever its direction; none when no position came around that time */
    std::optional<double> speed;
    bool isRight{false};
};

/** @brief How the motors stopped */
struct CutGrade
{
    /** @brief Whether the four motors were asked to turn, and did, just before the phase: else it
     *         is not the arm switch that stopped them */
    bool wereTurning{false};
    /** @brief From the phase given to rc to the first commands at 0, none turning after them; none
     *         when they do not end so */
    std::optional<act::os::Clock::duration> commandsAfter;
    /** @brief From these commands to the rotors stopped, the same way */
    std::optional<act::os::Clock::duration> rotorsAfter;
    bool isRight{false};
};

/**
 * @brief Grade the rates of a phase
 * @param record The flight
 * @param phase The phase, whose end is known
 * @param turn What its sticks ask for; none when they are at their center
 * @return The grade
 */
[[nodiscard]] RatesGrade gradeRates(const FlightRecord &record,
                                    std::size_t phase,
                                    const std::optional<ScriptedTurn> &turn);

/**
 * @brief Grade the speeds of the rotors in a phase with the drone armed on the ground, once they
 * had the time to reach the idle
 * @param record The flight
 * @param phase The phase, whose end is known
 * @return The grade
 */
[[nodiscard]] IdleGrade gradeIdle(const FlightRecord &record, std::size_t phase);

/**
 * @brief Grade the height of the drone at the end of a phase
 * @param record The flight
 * @param phase The phase, whose end is known
 * @return The grade
 */
[[nodiscard]] HeightGrade gradeClimb(const FlightRecord &record, std::size_t phase);

/**
 * @brief Grade the lowest height of the drone from the end of a phase to the start of another one
 * @param record The flight
 * @param after The phase whose end is the first time looked at
 * @param until The phase whose start is the last one, after the end of the other one
 * @return The grade
 */
[[nodiscard]] HeightGrade gradeLowest(const FlightRecord &record,
                                      std::size_t after,
                                      std::size_t until);

/**
 * @brief Grade the speed of the drone at the end of a phase, from the positions around it: what the
 *        next phase starts from
 * @param record The flight
 * @param phase The phase, whose end is known
 * @return The grade
 */
[[nodiscard]] HoverGrade gradeHover(const FlightRecord &record, std::size_t phase);

/**
 * @brief Grade the stop of the motors in a phase that disarms
 * @param record The flight
 * @param phase The phase, whose end is known
 * @return The grade
 */
[[nodiscard]] CutGrade gradeCut(const FlightRecord &record, std::size_t phase);

/** @return Whether no sample of the IMU was lost in the flight */
[[nodiscard]] bool areSamplesWhole(const FlightRecord &record);

} // namespace quadrille::flight
