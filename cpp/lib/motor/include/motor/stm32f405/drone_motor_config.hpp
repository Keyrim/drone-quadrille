#pragma once

#include "motor/models/motor_config.hpp"
#include "motor/models/motor_spin.hpp"

namespace quadrille::motor
{

/** @brief The motors of the drone: the output of the ESC that each place is on
 *         and the way that each motor turns (docs/hardware/hardware.md), and the thrust curve */
inline constexpr MotorConfig DRONE_MOTOR_CONFIG{
    .order = {.frontRight = 1, .rearLeft = 2, .frontLeft = 3, .rearRight = 0},
    // TBD: the curve; blocked by a measurement of the thrust, on a stand or in the first flights.
    // 0.55 is a start.
    .curve = 0.55F,
    .spin = MotorSpin::FRONT_RIGHT_CLOCKWISE,
};

static_assert(isValid(DRONE_MOTOR_CONFIG));

} // namespace quadrille::motor
