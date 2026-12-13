#pragma once

#include "imu/models/vector3.hpp"

#include <optional>

namespace quadrille::imu
{

/**
 * @brief What an IMU measures, in the axes of the MPU-6050 as printed on the GY-86
 * @note A measure is empty when it was not measured.
 */
struct ImuMeasures
{
    std::optional<Vector3> angularRate;   ///< The angular rate, in rad/s
    std::optional<Vector3> acceleration;  ///< The acceleration, in m/s^2
    std::optional<Vector3> magneticField; ///< The magnetic field, in microtesla
};

} // namespace quadrille::imu
