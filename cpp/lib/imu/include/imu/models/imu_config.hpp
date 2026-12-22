#pragma once

#include "imu/models/mounting.hpp"
#include "imu/models/sensor_calibration.hpp"
#include "imu/models/vector3.hpp"

#include <optional>

namespace quadrille::imu
{

/**
 * @brief What turns the measures of the sensors into those of the drone
 * @note With no value given, it corrects nothing and turns nothing: the measures are the raw ones.
 */
struct ImuConfig
{
    SensorCalibration gyroscope;     ///< Of the angular rate, its offset in rad/s
    SensorCalibration accelerometer; ///< Of the acceleration, its offset in m/s^2
    SensorCalibration compass;       ///< Of the magnetic field, its offset in microtesla
    Mounting mounting;               ///< How the sensors are fixed on the drone
    /** @brief The direction of up in the axes of the sensors, the drone level: what is left
     *         between the sensors and the drone, as they are never fixed quite flat. Of any
     *         length; empty when the mounting is exact */
    std::optional<Vector3> up;
};

/**
 * @brief Whether a configuration can be used
 * @param config The configuration
 * @return true when the mounting is a turn, each scale is above 0, and up is within 25 degrees of
 *         the axis that the mounting says points up
 */
[[nodiscard]] constexpr bool isValid(const ImuConfig &config)
{
    constexpr float LEAST_COS_SQUARED = 0.82F; // of 25 degrees
    const auto isPositive = [](const Vector3 &scale) {
        return scale.x > 0.0F && scale.y > 0.0F && scale.z > 0.0F;
    };
    if (!isTurn(config.mounting) || !isPositive(config.gyroscope.scale) ||
        !isPositive(config.accelerometer.scale) || !isPositive(config.compass.scale))
    {
        return false;
    }
    if (!config.up.has_value())
    {
        return true;
    }
    const Vector3 up = *config.up;
    const Vector3 expected = directionOf(config.mounting.up);
    const float along = (up.x * expected.x) + (up.y * expected.y) + (up.z * expected.z);
    const float square = (up.x * up.x) + (up.y * up.y) + (up.z * up.z);
    return along > 0.0F && along * along > LEAST_COS_SQUARED * square;
}

} // namespace quadrille::imu
