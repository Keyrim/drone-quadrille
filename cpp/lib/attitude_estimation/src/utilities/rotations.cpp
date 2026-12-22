#include "attitude_estimation/utilities/rotations.hpp"

#include "attitude_estimation/models/quaternion.hpp"
#include "imu/models/vector3.hpp"
#include "imu/utilities/vector3_math.hpp"

#include <cmath>

namespace quadrille::attitude_estimation
{

namespace
{

    /** @brief Under this angle, in radians, a turn is taken as its first order: exact in floats,
     *         and no division by an angle of zero */
    constexpr float LEAST_ANGLE = 1e-4F;

} // namespace

Quaternion product(const Quaternion &a, const Quaternion &b)
{
    return {.w = (a.w * b.w) - (a.x * b.x) - (a.y * b.y) - (a.z * b.z),
            .x = (a.w * b.x) + (a.x * b.w) + (a.y * b.z) - (a.z * b.y),
            .y = (a.w * b.y) - (a.x * b.z) + (a.y * b.w) + (a.z * b.x),
            .z = (a.w * b.z) + (a.x * b.y) - (a.y * b.x) + (a.z * b.w)};
}

Quaternion inverse(const Quaternion &turn)
{
    return {.w = turn.w, .x = -turn.x, .y = -turn.y, .z = -turn.z};
}

Quaternion normalized(const Quaternion &quaternion)
{
    const float share =
        1.0F / std::sqrt((quaternion.w * quaternion.w) + (quaternion.x * quaternion.x) +
                         (quaternion.y * quaternion.y) + (quaternion.z * quaternion.z));
    return {.w = share * quaternion.w,
            .x = share * quaternion.x,
            .y = share * quaternion.y,
            .z = share * quaternion.z};
}

imu::Vector3 rotate(const Quaternion &turn, const imu::Vector3 &vector)
{
    // turn × vector × inverse(turn), with fewer products.
    const imu::Vector3 axis{.x = turn.x, .y = turn.y, .z = turn.z};
    const imu::Vector3 twice = addScaled({}, 2.0F, cross(axis, vector));
    return addScaled(addScaled(vector, turn.w, twice), 1.0F, cross(axis, twice));
}

Quaternion fromRotation(const imu::Vector3 &rotation)
{
    const float angle = norm(rotation);
    const float half = angle / 2.0F;
    const float share = angle < LEAST_ANGLE ? 0.5F : std::sin(half) / angle;
    return {.w = std::cos(half),
            .x = share * rotation.x,
            .y = share * rotation.y,
            .z = share * rotation.z};
}

Quaternion fromUpAndNorth(const imu::Vector3 &up, const imu::Vector3 &north)
{
    // The rows of the matrix that takes a vector of the drone to the room: X, the east, Y, the
    // north, Z, up. Each part of its quaternion, squared and times 4, is on its diagonal: the
    // others are divided by the largest, which is never near zero.
    const imu::Vector3 east = cross(north, up);
    const float w = 1.0F + east.x + north.y + up.z;
    const float x = 1.0F + east.x - north.y - up.z;
    const float y = 1.0F - east.x + north.y - up.z;
    const float z = 1.0F - east.x - north.y + up.z;
    if (w >= x && w >= y && w >= z)
    {
        return normalized({.w = w, .x = up.y - north.z, .y = east.z - up.x, .z = north.x - east.y});
    }
    if (x >= y && x >= z)
    {
        return normalized({.w = up.y - north.z, .x = x, .y = east.y + north.x, .z = east.z + up.x});
    }
    if (y >= z)
    {
        return normalized({.w = east.z - up.x, .x = east.y + north.x, .y = y, .z = north.z + up.y});
    }
    return normalized({.w = north.x - east.y, .x = east.z + up.x, .y = north.z + up.y, .z = z});
}

} // namespace quadrille::attitude_estimation
