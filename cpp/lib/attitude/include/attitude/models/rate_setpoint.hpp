#pragma once

#include "imu/models/vector3.hpp"

namespace quadrille::attitude
{

/** @brief What is asked of the control of the rates; by default, not to turn, with no throttle */
struct RateSetpoint
{
    imu::Vector3 rate{}; ///< The angular rate wanted, in rad/s, in the axes of the drone
    float throttle{0};   ///< The thrust wanted of each motor before any turn, from 0 to 1
};

} // namespace quadrille::attitude
