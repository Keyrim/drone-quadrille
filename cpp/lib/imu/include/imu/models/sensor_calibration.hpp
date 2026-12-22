#pragma once

#include "imu/models/vector3.hpp"

namespace quadrille::imu
{

/**
 * @brief What corrects the measure of a sensor, along each of its own axes: the measure less the
 *        offset, then times the scale
 * @note With no value given, it corrects nothing.
 */
struct SensorCalibration
{
    Vector3 offset{};                               ///< Taken off the measure, in its unit
    Vector3 scale{.x = 1.0F, .y = 1.0F, .z = 1.0F}; ///< Multiplies what is left, above 0
};

} // namespace quadrille::imu
