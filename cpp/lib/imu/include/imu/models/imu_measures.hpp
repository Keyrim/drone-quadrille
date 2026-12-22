#pragma once

#include "imu/models/vector3.hpp"

#include <optional>

namespace quadrille::imu
{

/**
 * @brief What an IMU measures, in the axes of its sensors out of a backend, and calibrated, in the
 *        axes of the drone, X forward, Y left, Z up, once told to a listener
 * @note A measure is empty when it was not measured.
 */
struct ImuMeasures
{
    std::optional<Vector3> angularRate;  ///< The angular rate, in rad/s
    std::optional<Vector3> acceleration; ///< The acceleration, in m/s^2
};

} // namespace quadrille::imu
