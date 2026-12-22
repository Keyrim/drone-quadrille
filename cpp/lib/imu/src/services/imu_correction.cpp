#include "imu/services/imu_correction.hpp"

#include "imu/models/imu_config.hpp"
#include "imu/models/mounting.hpp"
#include "imu/models/sensor_calibration.hpp"
#include "imu/models/vector3.hpp"

#include <array>
#include <cmath>

namespace quadrille::imu
{

namespace
{

    /** @brief The scalar product of two vectors */
    float dot(const Vector3 &a, const Vector3 &b)
    {
        return (a.x * b.x) + (a.y * b.y) + (a.z * b.z);
    }

    /** @brief A vector times a value, plus another vector */
    Vector3 addScaled(const Vector3 &base, float value, const Vector3 &vector)
    {
        return {.x = base.x + (value * vector.x),
                .y = base.y + (value * vector.y),
                .z = base.z + (value * vector.z)};
    }

    /** @brief The axes of the drone, forward, left then up, in those of the sensors */
    std::array<Vector3, 3> axesOf(const ImuConfig &config)
    {
        const Vector3 forward = directionOf(config.mounting.forward);
        const Vector3 left = directionOf(config.mounting.left);
        const Vector3 up = directionOf(config.mounting.up);
        if (!config.up.has_value())
        {
            return {forward, left, up};
        }
        // Up is the measured one. Forward and left follow it by the smallest turn that takes the up
        // of the mounting to it: each loses along the sum of the two what it has along the measured
        // one. The sum is far from zero: a valid up is close to that of the mounting.
        const float length = std::sqrt(dot(*config.up, *config.up));
        const Vector3 measured = addScaled({}, 1.0F / length, *config.up);
        const Vector3 sum = addScaled(up, 1.0F, measured);
        const float share = 1.0F / (1.0F + dot(up, measured));
        return {addScaled(forward, -share * dot(forward, measured), sum),
                addScaled(left, -share * dot(left, measured), sum),
                measured};
    }

} // namespace

ImuCorrection::ImuCorrection(const ImuConfig &config)
    : m_gyroscope(config.gyroscope),
      m_accelerometer(config.accelerometer),
      m_compass(config.compass),
      m_axes(axesOf(config))
{
}

Vector3 ImuCorrection::angularRate(const Vector3 &raw) const
{
    return correct(m_gyroscope, raw);
}

Vector3 ImuCorrection::acceleration(const Vector3 &raw) const
{
    return correct(m_accelerometer, raw);
}

Vector3 ImuCorrection::magneticField(const Vector3 &raw) const
{
    return correct(m_compass, raw);
}

Vector3 ImuCorrection::correct(const SensorCalibration &calibration, const Vector3 &raw) const
{
    const Vector3 calibrated{.x = (raw.x - calibration.offset.x) * calibration.scale.x,
                             .y = (raw.y - calibration.offset.y) * calibration.scale.y,
                             .z = (raw.z - calibration.offset.z) * calibration.scale.z};
    return {.x = dot(m_axes[0], calibrated),
            .y = dot(m_axes[1], calibrated),
            .z = dot(m_axes[2], calibrated)};
}

} // namespace quadrille::imu
