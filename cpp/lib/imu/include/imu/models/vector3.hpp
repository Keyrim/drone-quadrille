#pragma once

namespace quadrille::imu
{

/** @brief A vector of three dimensions, in floats */
struct Vector3
{
    float x{0}; ///< Its component along X
    float y{0}; ///< Its component along Y
    float z{0}; ///< Its component along Z
};

} // namespace quadrille::imu
