#pragma once

#include "recorded_flight.hpp"

#include <act_os/clock.hpp>

#include <cstdint>
#include <span>
#include <vector>

namespace quadrille::diag
{
class DiagManager;
} // namespace quadrille::diag

namespace quadrille::attitude
{

class AbsAttitudeFilter;

/** @brief The gaps of a flight, in degrees, without their sign */
struct GapFigures
{
    float median{0};  ///< The one in the middle, of all of them
    float largest{0}; ///< The largest one
    float last{0};    ///< That of the last row
};

/** @brief How far a filter was from the exact orientation in one flight */
struct FlightFigures
{
    act::os::Clock::time_point start; ///< The time of its first row: the motors just released
    act::os::Clock::time_point end;   ///< The time of its last one
    GapFigures tilt;                  ///< Of the direction of up
    GapFigures heading;               ///< Of the heading
    std::uint32_t notNumbers{0};      ///< The rows whose gap is not a number, not in the figures
};

/**
 * @brief Give a filter what was recorded, as in flight, and compare what it says with the exact
 *        orientation
 * @note A flight goes from the first row whose thrusts are not all 0 to the last one, or to the
 *       last one before the ground, once the drone was up.
 * @param filter The filter, given nothing by anyone else
 * @param rows The recording
 * @param diag The logs of the estimator that starts the filter
 * @return The figures of each flight, in order
 */
[[nodiscard]] std::vector<FlightFigures> replay(AbsAttitudeFilter &filter,
                                                std::span<const RecordedRow> rows,
                                                diag::DiagManager &diag);

} // namespace quadrille::attitude
