#pragma once

#include <cstdint>

namespace quadrille::imu
{

/** @brief An axis of the sensors, with its sign */
enum class Axis : std::uint8_t
{
    PLUS_X,  ///< Along X
    MINUS_X, ///< Opposite to X
    PLUS_Y,  ///< Along Y
    MINUS_Y, ///< Opposite to Y
    PLUS_Z,  ///< Along Z
    MINUS_Z  ///< Opposite to Z
};

} // namespace quadrille::imu
