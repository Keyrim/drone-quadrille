#pragma once

#include <cstdint>

namespace quadrille::motor
{

/**
 * @brief The way that the motors turn, seen from above
 *
 * The two motors of a diagonal turn the same way, the two others the other way: the way of the
 * front right one gives the four.
 */
enum class MotorSpin : std::uint8_t
{
    FRONT_RIGHT_COUNTERCLOCKWISE, ///< And the rear left; the two others clockwise
    FRONT_RIGHT_CLOCKWISE         ///< And the rear left; the two others counterclockwise
};

} // namespace quadrille::motor
