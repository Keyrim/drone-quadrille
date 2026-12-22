#pragma once

#include "imu/models/vector3.hpp"

#include <cmath>

/**
 * @brief The turns of the truth, in doubles: written apart from the code tested, so that a sign
 *        wrong there is not wrong here too
 */
namespace quadrille::attitude_estimation::truth
{

/** @brief A quaternion holds half the angle of its turn */
inline constexpr double HALF = 0.5;

/** @brief A vector */
struct Vector
{
    double x{0.0}; ///< Along X
    double y{0.0}; ///< Along Y
    double z{0.0}; ///< Along Z
};

/** @brief A turn, as a quaternion of norm 1 */
struct Turn
{
    double w{1.0}; ///< The cosine of half the angle
    Vector v;      ///< The axis, times the sine of half the angle
};

/** @brief A vector of the code, in doubles */
inline Vector from(const imu::Vector3 &vector)
{
    return {.x = vector.x, .y = vector.y, .z = vector.z};
}

/** @brief A vector for the code, in floats */
inline imu::Vector3 toFloats(const Vector &vector)
{
    return {.x = static_cast<float>(vector.x),
            .y = static_cast<float>(vector.y),
            .z = static_cast<float>(vector.z)};
}

/** @brief The length of a vector */
inline double length(const Vector &vector)
{
    return std::hypot(vector.x, vector.y, vector.z);
}

/** @brief The vector product a × b */
inline Vector crossed(const Vector &a, const Vector &b)
{
    return {.x = (a.y * b.z) - (a.z * b.y),
            .y = (a.z * b.x) - (a.x * b.z),
            .z = (a.x * b.y) - (a.y * b.x)};
}

/** @brief The turn that undoes a turn */
inline Turn undone(const Turn &turn)
{
    return {.w = turn.w, .v = {.x = -turn.v.x, .y = -turn.v.y, .z = -turn.v.z}};
}

/** @brief The turn b, then a */
inline Turn times(const Turn &a, const Turn &b)
{
    const Vector square = crossed(a.v, b.v);
    return {.w = (a.w * b.w) - (a.v.x * b.v.x) - (a.v.y * b.v.y) - (a.v.z * b.v.z),
            .v = {.x = (a.w * b.v.x) + (b.w * a.v.x) + square.x,
                  .y = (a.w * b.v.y) + (b.w * a.v.y) + square.y,
                  .z = (a.w * b.v.z) + (b.w * a.v.z) + square.z}};
}

/** @brief A vector, turned */
inline Vector turned(const Turn &turn, const Vector &vector)
{
    return times(times(turn, {.w = 0.0, .v = vector}), undone(turn)).v;
}

/** @brief The turn around an axis, given times its angle in radians */
inline Turn around(const Vector &rotation)
{
    const double angle = length(rotation);
    if (angle == 0.0)
    {
        return {};
    }
    const double share = std::sin(HALF * angle) / angle;
    return {.w = std::cos(HALF * angle),
            .v = {.x = share * rotation.x, .y = share * rotation.y, .z = share * rotation.z}};
}

/** @brief The angle of a turn, in radians */
inline double angleOf(const Turn &turn)
{
    return std::atan2(length(turn.v), std::fabs(turn.w)) / HALF;
}

/** @brief The angle between two vectors, in radians */
inline double angleBetween(const Vector &a, const Vector &b)
{
    return std::atan2(length(crossed(a, b)), (a.x * b.x) + (a.y * b.y) + (a.z * b.z));
}

} // namespace quadrille::attitude_estimation::truth
