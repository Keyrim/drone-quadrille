#pragma once

namespace quadrille::motor
{

/**
 * @brief The command that gives a thrust
 *
 * The thrust goes as the square of the speed: the command is between a straight line and the
 * square root of the thrust, as the curve says.
 *
 * @param thrust The share of the most that the motor gives, limited to 0 to 1
 * @param curve The thrust curve, from 0, a straight line, to 1, the square root
 * @return The command, from 0 to 1: 0 for a thrust of 0, above 0 for a thrust above 0. NaN for a
 *         thrust that is NaN: the caller has it refused further on
 */
[[nodiscard]] float commandFor(float thrust, float curve);

} // namespace quadrille::motor
