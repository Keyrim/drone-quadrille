#pragma once

#include "imu/models/vector3.hpp"

#include <cmath>

namespace quadrille::imu
{

/**
 * @brief Get the scalar product of two vectors
 * @param a The first vector
 * @param b The second vector
 * @return a · b
 */
[[nodiscard]] inline float dot(const Vector3 &a, const Vector3 &b)
{
    return (a.x * b.x) + (a.y * b.y) + (a.z * b.z);
}

/**
 * @brief Get the vector product of two vectors
 * @param a The first vector
 * @param b The second vector
 * @return a × b: square to both, by the rule of the right hand
 */
[[nodiscard]] inline Vector3 cross(const Vector3 &a, const Vector3 &b)
{
    return {.x = (a.y * b.z) - (a.z * b.y),
            .y = (a.z * b.x) - (a.x * b.z),
            .z = (a.x * b.y) - (a.y * b.x)};
}

/**
 * @brief Get the length of a vector
 * @param vector The vector
 * @return Its norm, in its unit
 */
[[nodiscard]] inline float norm(const Vector3 &vector)
{
    return std::sqrt(dot(vector, vector));
}

/**
 * @brief Add to a vector another one times a value
 * @param base The vector added to
 * @param value What the other is multiplied by
 * @param vector The other vector
 * @return base + value × vector
 */
[[nodiscard]] inline Vector3 addScaled(const Vector3 &base, float value, const Vector3 &vector)
{
    return {.x = base.x + (value * vector.x),
            .y = base.y + (value * vector.y),
            .z = base.z + (value * vector.z)};
}

} // namespace quadrille::imu
