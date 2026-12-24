#pragma once

#include "esc/models/esc_commands.hpp"
#include "motor/models/motor_thrusts.hpp"

#include <array>
#include <string_view>

namespace quadrille::motor
{

/** @brief The names of the places of the motors, for the logs */
inline constexpr std::array<std::string_view, esc::ESC_OUTPUTS> PLACES{
    "front right", "rear left", "front left", "rear right"};

/**
 * @brief The thrusts of the motors, each by its place
 * @param levels A thrust per motor, in the order of PLACES
 * @return The same thrusts, each in the field of its place
 */
[[nodiscard]] constexpr MotorThrusts thrustsOf(const std::array<float, esc::ESC_OUTPUTS> &levels)
{
    return {.frontRight = levels[0],
            .rearLeft = levels[1],
            .frontLeft = levels[2],
            .rearRight = levels[3]};
}

} // namespace quadrille::motor
