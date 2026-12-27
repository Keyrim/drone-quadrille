#pragma once

#include "motor/models/motor_thrusts.hpp"

namespace quadrille::attitude
{

/**
 * @brief Whether the thrusts given to motor stop the four motors: they are cut, as one that flies
 *        never gets less than the idle
 * @param thrusts The thrusts
 * @return true when the four are 0
 */
[[nodiscard]] constexpr bool areStopped(const motor::MotorThrusts &thrusts)
{
    return thrusts.frontRight == 0.0F && thrusts.rearLeft == 0.0F && thrusts.frontLeft == 0.0F &&
           thrusts.rearRight == 0.0F;
}

} // namespace quadrille::attitude
