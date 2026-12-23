#pragma once

#include "motor/models/motor_config.hpp"

namespace quadrille::motor
{

/** @brief The motors of the drone: the output of the ESC that each place is on
 *         (docs/hardware/hardware.md), and the thrust curve */
inline constexpr MotorConfig DRONE_MOTOR_CONFIG{
    // TBD: the order; blocked by a measurement on the bench, the motor that each output turns. This
    // one is neutral: the places in the order of the outputs.
    .order = {.frontRight = 0, .rearLeft = 1, .frontLeft = 2, .rearRight = 3},
    // TBD: the curve; blocked by a measurement of the thrust, on a stand or in the first flights.
    // 0.55 is a start.
    .curve = 0.55F,
};

static_assert(isValid(DRONE_MOTOR_CONFIG));

} // namespace quadrille::motor
