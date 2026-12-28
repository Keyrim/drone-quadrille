#pragma once

#include "esc/models/esc_commands.hpp"
#include "motor/models/motor_spin.hpp"

#include <array>
#include <cstddef>

namespace quadrille::motor
{

/** @brief The output of the ESC that each place is on, from 0 */
struct MotorOrder
{
    std::size_t frontRight{0}; ///< Of the front right motor
    std::size_t rearLeft{1};   ///< Of the rear left motor
    std::size_t frontLeft{2};  ///< Of the front left motor
    std::size_t rearRight{3};  ///< Of the rear right motor
};

/**
 * @brief The settings of the motors
 * @note With no value given, the places are in the order of the outputs, a command is a speed, and
 *       the front right motor turns counterclockwise.
 */
struct MotorConfig
{
    MotorOrder order{}; ///< Where each motor is plugged
    /** @brief The thrust curve, from 0, a command in a straight line with the thrust, to 1, its
     *         square root */
    float curve{1.0F};
    /** @brief The way that the motors turn: that of the real ones, which nothing checks */
    MotorSpin spin{MotorSpin::FRONT_RIGHT_COUNTERCLOCKWISE};
};

/**
 * @brief Whether a configuration can be used
 * @param config The configuration
 * @return true when the four places are on four outputs of the ESC, each used once, and the curve
 *         is from 0 to 1
 */
[[nodiscard]] constexpr bool isValid(const MotorConfig &config)
{
    const std::array<std::size_t, esc::ESC_OUTPUTS> outputs{config.order.frontRight,
                                                            config.order.rearLeft,
                                                            config.order.frontLeft,
                                                            config.order.rearRight};
    std::array<bool, esc::ESC_OUTPUTS> used{};
    for (const std::size_t output : outputs)
    {
        if (output >= esc::ESC_OUTPUTS || used.at(output))
        {
            return false;
        }
        used.at(output) = true;
    }
    // False too for a curve that is not a number
    return config.curve >= 0.0F && config.curve <= 1.0F;
}

} // namespace quadrille::motor
