#pragma once

#include "imu/models/vector3.hpp"
#include "imu/types/axis.hpp"

namespace quadrille::imu
{

/**
 * @brief How the sensors are fixed on the drone: the axis of the sensors that points to each
 *        direction of the drone
 * @note With no value given, the axes of the sensors are those of the drone: X forward, Y left, Z
 *       up.
 */
struct Mounting
{
    Axis forward{Axis::PLUS_X}; ///< The axis that points forward
    Axis left{Axis::PLUS_Y};    ///< The axis that points to the left
    Axis up{Axis::PLUS_Z};      ///< The axis that points up
};

/**
 * @brief The direction of an axis, in the axes of the sensors
 * @param axis The axis
 * @return Its unit vector
 */
[[nodiscard]] constexpr Vector3 directionOf(Axis axis)
{
    switch (axis)
    {
        case Axis::PLUS_X:
            return {.x = 1.0F};
        case Axis::MINUS_X:
            return {.x = -1.0F};
        case Axis::PLUS_Y:
            return {.y = 1.0F};
        case Axis::MINUS_Y:
            return {.y = -1.0F};
        case Axis::PLUS_Z:
            return {.z = 1.0F};
        case Axis::MINUS_Z:
            return {.z = -1.0F};
    }
    return {};
}

/**
 * @brief Whether a mounting can be made with a real board: a turn of it, neither an axis given
 *        twice nor a mirror
 * @param mounting The mounting
 * @return true when forward, left and up follow one another as X, Y and Z do
 */
[[nodiscard]] constexpr bool isTurn(const Mounting &mounting)
{
    const Vector3 forward = directionOf(mounting.forward);
    const Vector3 left = directionOf(mounting.left);
    const Vector3 up = directionOf(mounting.up);
    // The cross product of forward and left, along up: 1 for a turn, -1 for a mirror, 0 when an
    // axis is given twice.
    const float along = ((forward.y * left.z - forward.z * left.y) * up.x) +
                        ((forward.z * left.x - forward.x * left.z) * up.y) +
                        ((forward.x * left.y - forward.y * left.x) * up.z);
    return along > 0.0F;
}

} // namespace quadrille::imu
