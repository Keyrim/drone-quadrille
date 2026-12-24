#pragma once

namespace quadrille::motor
{

/**
 * @brief The thrust wanted of each motor, by its place on the drone
 *
 * Each is a share of the most that a motor gives, from 0, stopped, to 1.
 */
struct MotorThrusts
{
    float frontRight{0}; ///< Of the front right motor
    float rearLeft{0};   ///< Of the rear left motor
    float frontLeft{0};  ///< Of the front left motor
    float rearRight{0};  ///< Of the rear right motor
};

} // namespace quadrille::motor
