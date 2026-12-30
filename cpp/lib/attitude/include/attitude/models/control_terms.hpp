#pragma once

#include "imu/models/vector3.hpp"

namespace quadrille::attitude
{

/**
 * @brief What each term of the control gives, as a demand around each axis, signed as it is added:
 *        their sum and the torque of the spin are the demand of a sample
 */
struct ControlTerms
{
    imu::Vector3 proportional; ///< Of the gap to the rate wanted
    imu::Vector3 integral;     ///< Of the same gap, over the flight
    imu::Vector3 derivative;   ///< Against the change of the rate measured
};

} // namespace quadrille::attitude
